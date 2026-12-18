@echo off
echo JetAuto USB diagnostics - read only. Ctrl+C to exit.
ssh -T -o BatchMode=yes -o ProxyCommand=none -o ProxyJump=none -o ConnectTimeout=5 -o HostName=192.168.1.122 -o HostKeyAlias=192.168.1.120 -o StrictHostKeyChecking=yes jetson "while true; do date; lsusb; ls -l /dev/serial/by-id/ 2>/dev/null; lsusb -d 1a86:55d4 >/dev/null || echo USB_55D4_MISSING; if test -c /dev/rrc; then ls -l /dev/rrc; docker exec jetauto test -c /dev/rrc && echo CONTAINER_RRC_OK || echo CHECK_CONTAINER; else echo HOST_RRC_MISSING; fi; sleep 3; done"
pause

