#!/usr/bin/env bash
# Run ON THE PI, with its Ethernet cable plugged in:
#
#   sudo bash ~/e/robot/scripts/setup-pi-wifi.sh
#
# Lets the Pi make its own Wi-Fi ("robotpi", Pi at 10.42.0.1) whenever it has
# not joined a Wi-Fi it knows. Ethernet is left as it was, so a mistake here
# cannot lock you out. Safe to run again.
set -euo pipefail

fail() { printf '\nSTOPPED: %s\n' "$*" >&2; exit 1; }
[[ $EUID -eq 0 ]] || fail "run it with sudo."
ip -4 -br addr show eth0 | grep -q ' UP .*[0-9]/' || fail "plug in the Ethernet cable first."

ask_password() {  # $1: question. Sets REPLY_PASSWORD.
  local again
  while true; do
    read -rsp "$1 (8 to 63 letters or numbers, nothing shows): " REPLY_PASSWORD; echo
    [[ $REPLY_PASSWORD =~ ^[A-Za-z0-9]{8,63}$ ]] || { echo "Must be 8 to 63 letters or numbers."; continue; }
    read -rsp "Type it again: " again; echo
    [[ $again == "$REPLY_PASSWORD" ]] && return
    echo "Those did not match."
  done
}
ask_password "Choose a password for the Pi's own Wi-Fi"
hotspot_password=$REPLY_PASSWORD

echo "== Installing the Wi-Fi manager"
DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a apt-get -o DPkg::Lock::Timeout=600 update -q
DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a apt-get -o DPkg::Lock::Timeout=600 \
  install -y -q network-manager dnsmasq-base iptables

echo "== Handing the Wi-Fi over to it"
mkdir -p /root/netplan-before-hotspot
cp -an /etc/netplan/. /root/netplan-before-hotspot/
echo 'network: {config: disabled}' >/etc/cloud/cloud.cfg.d/99-disable-network-config.cfg
# Take wlan0 out of netplan, keeping any Wi-Fi it knew as a NetworkManager
# profile. Ethernet becomes "optional" so start-up never waits for a cable.
python3 - <<'PY'
import glob, hashlib, os, uuid, yaml
PROFILES = "/etc/NetworkManager/system-connections"
for path in glob.glob("/etc/netplan/*.yaml"):
    if os.path.basename(path).startswith("90-NM-"):
        continue
    config = yaml.safe_load(open(path)) or {}
    network = config.get("network", {})
    wifis = network.pop("wifis", {})
    for ethernet in network.get("ethernets", {}).values():
        ethernet["optional"] = True
    for wifi in wifis.values():
        for ssid, point in (wifi.get("access-points") or {}).items():
            ssid, point = str(ssid), point or {}
            password = point.get("password") or point.get("auth", {}).get("password")
            if not password:
                print(f"Skipped a saved Wi-Fi with no simple password: {ssid}")
                continue
            name = "saved-" + hashlib.sha256(ssid.encode()).hexdigest()[:8]
            octets = "".join(f"{byte};" for byte in ssid.encode())
            target = f"{PROFILES}/{name}.nmconnection"
            secret = str(password).replace("\\", "\\\\")
            with os.fdopen(os.open(target, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), "w") as out:
                out.write(f"[connection]\nid={name}\nuuid={uuid.uuid4()}\ntype=wifi\n"
                          f"interface-name=wlan0\nautoconnect-priority=10\n\n"
                          f"[wifi]\nmode=infrastructure\nssid={octets}\n\n"
                          f"[wifi-security]\nkey-mgmt=wpa-psk\npsk={secret}\n\n"
                          f"[ipv4]\nmethod=auto\n\n[ipv6]\nmethod=auto\n")
            print(f"Kept a Wi-Fi the Pi already knew: {ssid}")
    with open(path, "w") as out:
        yaml.safe_dump(config, out, sort_keys=False)
    os.chmod(path, 0o600)
PY

install -m 600 /dev/null /etc/NetworkManager/system-connections/robot-hotspot.nmconnection
cat >/etc/NetworkManager/system-connections/robot-hotspot.nmconnection <<EOF
[connection]
id=robot-hotspot
uuid=$(cat /proc/sys/kernel/random/uuid)
type=wifi
interface-name=wlan0
autoconnect=false

[wifi]
mode=ap
ssid=robotpi
band=bg
channel=6

[wifi-security]
key-mgmt=wpa-psk
proto=rsn;
pairwise=ccmp;
group=ccmp;
pmf=1
psk=$hotspot_password

[ipv4]
method=shared
address1=10.42.0.1/24

[ipv6]
method=disabled
EOF

echo "== Starting its own Wi-Fi whenever no known one is found"
cat >/usr/local/sbin/robot-wifi-fallback <<'EOF'
#!/bin/sh
# Wi-Fi idle for three looks in a row (about 30 seconds): start the hotspot.
misses=0
while sleep 10; do
  case $(nmcli -g GENERAL.STATE device show wlan0 2>/dev/null) in
    100*) misses=0 ;;
    *) misses=$((misses + 1)) ;;
  esac
  if [ "$misses" -ge 3 ]; then
    nmcli radio wifi on
    nmcli --wait 30 connection up robot-hotspot
    misses=0
  fi
done
EOF
chmod 755 /usr/local/sbin/robot-wifi-fallback
cat >/etc/systemd/system/robot-wifi-fallback.service <<'EOF'
[Unit]
Description=Start the Pi's own Wi-Fi when no known Wi-Fi is found
After=NetworkManager.service

[Service]
ExecStart=/usr/local/sbin/robot-wifi-fallback
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
EOF
# With no network at the test site, these would only hold up start-up.
systemctl mask systemd-networkd-wait-online.service NetworkManager-wait-online.service
netplan apply
systemctl daemon-reload
systemctl enable NetworkManager robot-wifi-fallback
systemctl restart NetworkManager
systemctl restart robot-wifi-fallback

echo "== Waiting up to 90 seconds for the Wi-Fi"
for _ in $(seq 45); do
  sleep 2
  case $(nmcli -g GENERAL.STATE device show wlan0 2>/dev/null) in 100*) break ;; esac
done
now=$(nmcli -g GENERAL.CONNECTION device show wlan0)
case $now in
  robot-hotspot) printf '\nALL DONE. The Pi is making its own Wi-Fi, named: robotpi\n' ;;
  saved-*) printf '\nALL DONE. The Pi joined a Wi-Fi it knows; it makes its own only when that is missing.\n' ;;
  *) fail "the Wi-Fi did not start. Leave the cable in and tell Claude." ;;
esac
