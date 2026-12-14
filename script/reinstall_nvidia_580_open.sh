#!/usr/bin/env bash
# NVIDIA 580 드라이버를 open 커널 모듈 판(nvidia-driver-580-open)으로 다시 깔고 재부팅한다.
# Ubuntu(apt · dkms) 전용이고, 드라이버를 바꾸므로 sudo 가 필요하다.
#
#   bash script/reinstall_nvidia_580_open.sh             # 바꾸고 10 초 뒤 재부팅
#   DRY_RUN=1 bash script/reinstall_nvidia_580_open.sh   # 할 일만 출력하고 아무것도 바꾸지 않는다
#
# 왜: RTX 50 시리즈(Blackwell) GPU 는 open 커널 모듈만 지원한다. 예전 모듈 패키지(nvidia-driver-580,
# linux-modules-nvidia-580-*)가 남아 있으면 -open 을 깔아도 그 모듈이 먼저 올라와서, dmesg 에
# "requires use of the NVIDIA open kernel modules" 가 찍히고 nvidia-smi 는 "No devices were found" 를 낸다.
set -euo pipefail

BRANCH="${DRIVER_BRANCH:-580}"
run() { if [ -n "${DRY_RUN:-}" ]; then echo "  (dry-run) $*"; else "$@"; fi; }
license() { modinfo -F license nvidia 2>/dev/null || true; }   # open: "Dual MIT/GPL", 예전 모듈: "NVIDIA"

# 설치된 예전(open 이 아닌) 커널 모듈 패키지
closed=$(dpkg-query -W -f='${db:Status-Abbrev} ${Package}\n' 2>/dev/null \
    | awk '$1 ~ /^ii/ {print $2}' \
    | grep -E "^(nvidia-(driver|dkms|kernel-source)-${BRANCH}|linux-modules-nvidia-${BRANCH}-)" \
    | grep -v -- '-open' || true)

echo "현재 nvidia 모듈 license : $(license)   (open 이면 Dual MIT/GPL)"
echo "지울 예전 모듈 패키지    :" ${closed:-없음}
if [ -z "${closed}" ] && [ "$(license)" = "Dual MIT/GPL" ]; then
    echo "✅ 이미 open 커널 모듈입니다. 바꿀 것이 없습니다."
    exit 0
fi

# 1) open 판 설치와 예전 판 제거를 apt 한 번에 한다(패키지 이름 끝의 '-' 가 제거). 드라이버가 없는 순간이 생기지 않는다.
remove=()
for p in ${closed}; do remove+=("${p}-"); done
run sudo apt-get update
run sudo apt-get install -y "nvidia-driver-${BRANCH}-open" "nvidia-dkms-${BRANCH}-open" "linux-headers-$(uname -r)" \
    ${remove[@]+"${remove[@]}"}

# 2) 예전 판과 open 판은 같은 DKMS 이름(nvidia/<버전>)을 쓴다. 섞인 모듈을 지우고 open 으로 다시 빌드한다.
for m in $(dkms status nvidia 2>/dev/null | cut -d, -f1 | sort -u); do
    run sudo dkms remove "${m}" --all
done
run sudo apt-get install --reinstall -y "nvidia-dkms-${BRANCH}-open"
run sudo update-initramfs -u

# 3) 재부팅 전에 확인한다. modinfo 는 디스크의 모듈 파일을 읽으므로 재부팅 전에도 바뀐 것이 보인다.
if [ -n "${DRY_RUN:-}" ]; then
    echo "(dry-run) 여기까지입니다. 실제로 바꾸려면 DRY_RUN 없이 실행하세요."
    exit 0
fi
if [ "$(license)" != "Dual MIT/GPL" ]; then
    echo "❌ 아직 open 모듈이 아닙니다: $(modinfo -F filename nvidia 2>/dev/null) ($(license)). 재부팅하지 않습니다."
    exit 1
fi
echo "✅ open 모듈로 바꿨습니다: $(modinfo -F filename nvidia)"
echo "   10 초 뒤 재부팅합니다(취소: Ctrl+C). 재부팅 후 nvidia-smi 로 GPU 가 보이는지 확인하세요."
sleep 10
sudo reboot
