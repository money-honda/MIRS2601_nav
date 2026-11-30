"""Explicit loopback-only transport for tests; never use hardware domain 90."""
import os
from pathlib import Path


def configure(domain):
    if domain not in (91,92):raise ValueError('Only isolated test domains are permitted')
    peers=''.join(f'<locator><udpv4><address>127.0.0.1</address><port>{7400+250*domain+10+2*i}</port></udpv4></locator>' for i in range(20))
    profile=Path(__file__).with_name(f'test-fastdds-domain-{domain}.xml')
    profile.write_text('<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">'
        '<transport_descriptors><transport_descriptor><transport_id>test_loopback</transport_id><type>UDPv4</type>'
        '<interfaceWhiteList><address>127.0.0.1</address></interfaceWhiteList></transport_descriptor></transport_descriptors>'
        '<participant profile_name="test_local" is_default_profile="true"><rtps><builtin><initialPeersList>'+peers+
        '</initialPeersList></builtin><userTransports><transport_id>test_loopback</transport_id></userTransports>'
        '<useBuiltinTransports>false</useBuiltinTransports></rtps></participant></profiles>')
    os.environ.update(ROS_DOMAIN_ID=str(domain),RMW_IMPLEMENTATION='rmw_fastrtps_cpp',FASTRTPS_DEFAULT_PROFILES_FILE=str(profile))
    for key in ('ROS_LOCALHOST_ONLY','ROS_AUTOMATIC_DISCOVERY_RANGE','ROS_STATIC_PEERS'):os.environ.pop(key,None)
