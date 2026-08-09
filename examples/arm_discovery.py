# Purpose:
# Scan the local subnet for Trossen arm controllers. Safe first test: no
# motion, just confirms the host machine can see the arm on the network.
#
# Hardware setup:
# 1. Arm powered on and connected via Ethernet, on the 192.168.1.x subnet.

import trossen_arm

if __name__ == "__main__":
    subnet = "192.168.1"
    ip_start = 1
    ip_end = 254
    timeout = 0.01

    print(f"Scanning {subnet}.{ip_start} - {subnet}.{ip_end} (timeout={timeout}s)...")

    discover_results = trossen_arm.TrossenArmDriver.discover(
        subnet=subnet,
        ip_start=ip_start,
        ip_end=ip_end,
        timeout=timeout,
    )

    print(f"\nFound {len(discover_results)} arm(s):")
    for discover_result in discover_results:
        print(
            f"  ip={discover_result.ip}"
            f"  model={trossen_arm.MODEL_NAME[discover_result.model]}"
            f"  firmware={discover_result.firmware_version}"
            f"  error_state={trossen_arm.ERROR_INFORMATION[discover_result.error_state]}"
        )
