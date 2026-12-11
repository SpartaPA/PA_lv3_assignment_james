# 로봇 재부팅 후: 접속 대기 → bringup(로봇에서 독립 실행) → 분할 창 재시작·준비 확인
IP=$(bash ~/PA_lv3_assignment_james/tools/real/resolve_robot_ip.sh papimon june) || exit 1
printf '%s\n' "$IP" > ~/.papimon_ip
for i in $(seq 40); do timeout 10 ssh -n -o BatchMode=yes -o ConnectTimeout=5 papimon true 2>/dev/null && break; sleep 3; done
timeout 10 ssh -n -o BatchMode=yes papimon true || { echo "로봇 접속 안 됨 ($IP)"; exit 1; }
echo "[$(date +%T)] 로봇 접속"
bash ~/lv3_runs/bu.sh || exit 1
bash ~/lv3_runs/restart.sh || exit 1
LIVE_IP=$(bash ~/PA_lv3_assignment_james/tools/real/resolve_robot_ip.sh papimon june) || {
  echo "기동 실패: Pi SSH 재확인 실패. 집기 테스트를 시작하지 마세요."
  exit 1
}
[ "$LIVE_IP" = "$IP" ] || {
  echo "기동 실패: Pi IP 변경 ($IP -> $LIVE_IP). up을 다시 실행하세요."
  exit 1
}
echo "[$(date +%T)] 망: $(ping -c10 -i0.3 -q $IP | tail -2 | tr '\n' ' ')"
