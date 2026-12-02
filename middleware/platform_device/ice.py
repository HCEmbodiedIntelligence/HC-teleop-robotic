"""Build aiortc ICE configuration from the platform's short-lived credentials."""

import asyncio
from ipaddress import ip_address

from aioice import TransportPolicy
from aioice.turn import TurnTransport
from aiortc import RTCConfiguration, RTCIceServer
from aiortc.sdp import SessionDescription

TURN_MARKER = "a=x-hc-turn:relay-tcp-v1"


def rtc_configuration(servers):
    # aiortc uses only the first supported TURN URL. Prefer the production
    # TCP route, keeping each URL associated with its original credentials.
    choices = []
    for server in servers:
        urls = server["urls"]
        for url in [urls] if isinstance(urls, str) else urls:
            choices.append(RTCIceServer(**{**server, "urls": url}))

    def priority(choice):
        url = choice.urls.lower()
        return 0 if url.startswith("turns:") or (
            url.startswith("turn:") and url.endswith("?transport=tcp")
        ) else 1

    return RTCConfiguration(sorted(choices, key=priority))


def require_turn(ice, *, remote_relays=None):
    # aiortc has no per-PC iceTransportPolicy. In aioice, RELAY alone hides host
    # candidates from SDP but still opens host sockets, which accept prflx checks.
    # Only this peer's gatherer changes. Camera LAN connections keep their normal ICE.
    if not (ice.turn_server and ice.turn_username and ice.turn_password):
        raise ValueError("session has no TURN credentials")
    if remote_relays is not None and (not remote_relays or ice.turn_transport != "tcp"):
        raise ValueError("strict workstation requires signed TURN over TCP")
    if ice._protocols or ice.local_candidates:
        raise ValueError("relay policy must be installed before gathering")
    original = ice.get_component_candidates

    async def gather(component, addresses, timeout=5):
        # aioice gathers the TURN allocation in a child task. Let it finish or
        # time out before close() reclaims the allocation on a cancelled offer.
        allocated = asyncio.create_task(original(component=component, addresses=[], timeout=timeout))
        try:
            candidates = await asyncio.shield(allocated)
        except asyncio.CancelledError:
            await asyncio.gather(allocated, return_exceptions=True)
            raise
        if (not candidates or any(c.type != "relay" for c in candidates)
                or not ice._protocols or any(not isinstance(p.transport, TurnTransport)
                                            for p in ice._protocols)):
            raise RuntimeError("no dedicated TURN allocation")
        if remote_relays is not None:
            # The platform issues one TURN service for this lease. Require its
            # actual allocated relay IP as well as the operator's advertised port.
            # A candidate labelled "relay" at a workstation/LAN address is insufficient.
            service_ips = {str(ip_address(c.host)) for c in candidates}
            if any(ip not in service_ips for ip, _ in remote_relays):
                raise ValueError("workstation candidate outside allocated TURN service")
            if ice._early_checks or not ice._queue.empty():
                raise ValueError("unexpected traffic before workstation TURN verification")
            # An incoming STUN check may otherwise introduce an unadvertised
            # prflx path. Gate every datagram (also DTLS/SRTP) before aioice
            # strips its source address. Remote addresses come from the lease SDP.
            for protocol in ice._protocols:
                receive = protocol.datagram_received
                def receive_relay(data, addr, receive=receive):
                    if addr[:2] in remote_relays:
                        receive(data, addr)
                protocol.datagram_received = receive_relay
        return candidates

    ice._transport_policy = TransportPolicy.RELAY
    ice.get_component_candidates = gather


def selected_relay(ice, remote_relays=None):
    pair = ice._nominated.get(1)
    if not pair or pair.local_candidate.type != "relay" or not isinstance(pair.protocol.transport, TurnTransport):
        return None
    if remote_relays is not None and (ice.turn_transport != "tcp"
                                     or pair.remote_candidate.type != "relay"
                                     or pair.remote_addr not in remote_relays):
        return None
    return dict(local="relay", remote=pair.remote_candidate.type,
                local_address=pair.local_addr, remote_address=pair.remote_addr)


def workstation_relay_offer(sdp, remote):
    lines = sdp.splitlines()
    markers = [idx for idx, line in enumerate(lines) if line.startswith("a=x-hc-turn:")]
    if not markers:
        return None
    first_media = next((idx for idx, line in enumerate(lines) if line.startswith("m=")), 0)
    if (len(markers) != 1 or markers[0] >= first_media or lines[markers[0]] != TURN_MARKER
            or any(line.startswith("a=remote-candidates:") for line in lines)):
        raise ValueError("invalid strict workstation SDP marker or candidates")
    videos = [m for m in remote.media if m.kind == "video"]
    data = [m for m in remote.media if m.kind == "application"]
    mids = {m.rtp.muxId for m in remote.media}
    groups = [g.items for g in remote.group if g.semantic == "BUNDLE"]
    if (len(remote.media) != 4 or len(videos) != 3 or len(data) != 1
            or any(m.port == 0 for m in remote.media)
            or any(m.direction != "recvonly" or not m.rtcp_mux for m in videos)
            or len(mids) != 4 or None in mids or len(groups) != 1
            or len(groups[0]) != 4 or set(groups[0]) != mids):
        raise ValueError("strict workstation requires one three-video and SCTP BUNDLE")
    tag = next(m for m in remote.media if m.rtp.muxId == groups[0][0])
    if not tag.ice_candidates:
        raise ValueError("strict workstation BUNDLE tag has no relay candidates")
    remotes = set()
    for media in remote.media:
        if len(media.ice_candidates) > 64:
            raise ValueError("too many workstation candidates")
        for c in media.ice_candidates:
            if c.type != "relay" or c.component != 1 or c.protocol.lower() != "udp" or not 0 < c.port < 65536:
                raise ValueError("strict workstation requires relay-only candidates")
            addr = str(ip_address(c.ip)), c.port
            if media is tag:
                remotes.add(addr)
    return frozenset(remotes)


def workstation_relay_answer(sdp):
    desc = SessionDescription.parse(sdp)
    for media in desc.media:
        if not media.ice_candidates or any(c.type != "relay" for c in media.ice_candidates):
            raise ValueError("strict workstation answer has non-relay transport")
        for candidate in media.ice_candidates:
            candidate.relatedAddress = candidate.relatedPort = None
        media.host, media.port = media.ice_candidates[0].ip, media.ice_candidates[0].port
    return str(desc).replace("\r\nm=", "\r\n" + TURN_MARKER + "\r\nm=", 1)
