"""Build aiortc ICE configuration from the platform's short-lived credentials."""

from aiortc import RTCConfiguration, RTCIceServer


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
