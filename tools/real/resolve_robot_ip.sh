#!/usr/bin/env bash
# Resolve via an authenticated SSH connection; never trust a cached DHCP address.
set -euo pipefail
robot_host="${1:?robot hostname required}"
robot_user="${2:?robot user required}"
reply=""
cached_ip=$(cat "$HOME/.${robot_host}_ip" 2>/dev/null || true)
for endpoint in "$robot_host.local" "$cached_ip"; do
  [ -n "$endpoint" ] || continue
  if reply=$(timeout 8 ssh -n -o BatchMode=yes -o StrictHostKeyChecking=yes \
      -o HostKeyAlias="$robot_host.local" -o ConnectTimeout=4 \
      "$robot_user@$endpoint" 'hostname; printf "%s\n" "$SSH_CONNECTION"'); then
    break
  fi
  reply=""
done
[ -n "$reply" ] || {
  echo "로봇 SSH 확인 실패: $robot_user@$robot_host.local / cached=$cached_ip" >&2; exit 1;
}
read -r actual_host <<< "$reply"
[ "$actual_host" = "$robot_host" ] || {
  echo "로봇 이름 불일치: expected=$robot_host actual=$actual_host" >&2; exit 1;
}
read -r client_ip client_port server_ip server_port <<< "$(printf '%s\n' "$reply" | tail -n 1)"
[[ "$server_ip" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]] || {
  echo "로봇 IPv4 확인 실패: $server_ip" >&2; exit 1;
}
printf '%s\n' "$server_ip"
