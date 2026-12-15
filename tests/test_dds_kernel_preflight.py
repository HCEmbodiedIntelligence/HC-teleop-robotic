"""Tests for kernel DDS preflight checks and FastDDS XML example profile."""
from pathlib import Path
from xml.etree import ElementTree

from tools.diagnostics.dds_kernel_preflight import evaluate_kernel_dds_sysctls

ROOT = Path(__file__).resolve().parents[1]


def test_evaluate_kernel_dds_sysctls_flags_stock_defaults():
    stock = {
        "net.core.rmem_max": 212992,
        "net.core.wmem_max": 212992,
        "net.ipv4.ipfrag_high_thresh": 4194304,
        "net.ipv4.ipfrag_time": 30,
    }
    issues = evaluate_kernel_dds_sysctls(stock)
    assert len(issues) == 4
    assert any("rmem_max=212992" in item for item in issues)
    assert any("ipfrag_time=30" in item for item in issues)


def test_evaluate_kernel_dds_sysctls_accepts_tuned_values():
    tuned = {
        "net.core.rmem_max": 67108864,
        "net.core.wmem_max": 67108864,
        "net.ipv4.ipfrag_high_thresh": 134217728,
        "net.ipv4.ipfrag_time": 3,
    }
    assert evaluate_kernel_dds_sysctls(tuned) == []


def test_shm_profile_example_is_valid_xml_with_loopback():
    profile_path = ROOT / "tools/deploy/ros2_dds_tuning/shm_profile.xml.example"
    raw = profile_path.read_text(encoding="utf-8")
    assert raw.startswith("<?xml")
    root = ElementTree.fromstring(raw)
    ns = {"f": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}
    shm_sizes = [
        el.findtext("f:segment_size", default="", namespaces=ns)
        for el in root.findall(".//f:transport_descriptor[f:type='SHM']", ns)
    ]
    assert shm_sizes == ["134217728"]
    udp_descs = root.findall(".//f:transport_descriptor[f:type='UDPv4']", ns)
    assert len(udp_descs) == 1
    assert udp_descs[0].findtext("f:sendBufferSize", default="", namespaces=ns) == "16777216"
    assert udp_descs[0].findtext("f:receiveBufferSize", default="", namespaces=ns) == "16777216"
    addresses = [
        el.text
        for el in udp_descs[0].findall("f:interfaceWhiteList/f:address", ns)
    ]
    assert "127.0.0.1" in addresses
