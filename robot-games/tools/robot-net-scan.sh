#!/usr/bin/env bash
# robot-net-scan.sh — 机器人网络探测
# 用途:现场网络条件会变(演示时的 8080 服务、不同网段等)。
#       插上网线后跑这个脚本,自动列出:
#       1) 本机各网卡 IPv4
#       2) 候选主机里谁活着(默认网关 .1 猜测 + 已知机器人地址)
#       3) 活着的主机上哪些常用服务端口开着
#       4) Web 端口的页面标题(一眼认出是什么服务)
#
# 用法:
#   bash tools/robot-net-scan.sh                  # 扫默认候选
#   bash tools/robot-net-scan.sh 10.0.0.5 10.0.0.6  # 追加指定目标

PORTS="22 80 443 1448 3000 5000 8000 8080 8081 8443 8888 9090 9091 11311"
HTTPS_PORTS="443 8443"

echo "===== 1. 本机 IPv4 地址 ====="
mapfile -t MYIPS < <(ipconfig | grep "IPv4" | grep -oE '([0-9]{1,3}\.){3}[0-9]{1,3}')
for ip in "${MYIPS[@]}"; do echo "  $ip"; done
[ ${#MYIPS[@]} -eq 0 ] && echo "  (没拿到任何 IPv4,检查网线/网卡)"

# ---- 组装候选目标:每个本机网段的 .1 + 已知机器人地址 + 命令行参数 ----
declare -A SEEN
CANDS=()
add_cand() { [[ -n "$1" && -z "${SEEN[$1]}" ]] && { SEEN[$1]=1; CANDS+=("$1"); }; }

for ip in "${MYIPS[@]}"; do
  [[ $ip == 127.* ]] && continue
  add_cand "${ip%.*}.1"
done
# 已知机器人地址(见 CLAUDE.md「机器人网络与接入」)
add_cand "192.168.11.1"   # 思岚底盘(Web:80 / API:1448)
add_cand "192.168.41.1"   # 运控 x86 主控(SSH)
add_cand "192.168.41.2"   # Orin(SSH,深度相机等)
for a in "$@"; do add_cand "$a"; done
# 排除本机自己
for ip in "${MYIPS[@]}"; do unset "SEEN[$ip]" 2>/dev/null; done
CANDS=($(for c in "${CANDS[@]}"; do [[ " ${MYIPS[*]} " != *" $c "* ]] && echo "$c"; done))

echo
echo "===== 2. 主机探测(ping) ====="
ALIVE=()
for c in "${CANDS[@]}"; do
  if ping -n 1 -w 600 "$c" 2>/dev/null | grep -q "TTL="; then
    echo "  [在线] $c"
    ALIVE+=("$c")
  else
    echo "  [不通] $c"
  fi
done
[ ${#ALIVE[@]} -eq 0 ] && { echo; echo "没有任何主机在线——检查网线插的是哪个口、本机 IP 网段对不对"; exit 1; }

echo
echo "===== 3. 端口扫描(常用服务端口) ====="
for host in "${ALIVE[@]}"; do
  echo "--- $host ---"
  found=0
  for p in $PORTS; do
    if (echo > "/dev/tcp/$host/$p") 2>/dev/null; then
      printf "  OPEN  %-6s" "$p"
      # Web 端口顺手抓标题
      case " $HTTPS_PORTS " in
        *" $p "*) url="https://$host:$p/"; extra="-k" ;;
        *)        url="http://$host:$p/";  extra="" ;;
      esac
      case "$p" in
        22)     echo "(SSH)" ;;
        11311)  echo "(ROS1 master?)" ;;
        *)
          title=$(curl -s -m 3 $extra -L "$url" 2>/dev/null | tr -d '\r\n' | sed -n 's/.*<title>\(.*\)<\/title>.*/\1/ip' | head -c 80)
          [ -n "$title" ] && echo "  ← $title" || echo ;;
      esac
      found=1
    fi
  done
  [ $found -eq 0 ] && echo "  (常用端口全关,可能服务用了冷门端口)"
done

echo
echo "===== 完成 ====="
echo "提示:找到 Web 端口后,浏览器直接访问对应 http://IP:端口/ 即可。"
echo "      找主控 SSH:ssh ubuntu@<IP>(41 网段需先把本机改成静态 192.168.41.xx,见 CLAUDE.md)"
