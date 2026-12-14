#!/usr/bin/env bash
# ==============================================================================
#  check_env_V1.2.sh —— inno_lidar_ros 编译 / 运行环境自检脚本（V1.2）
#
#  仓库   : https://github.com/innolidar/inno_lidar_ros
#  系统   : Ubuntu 20.04 / 22.04 / 24.04     架构: x86_64 / aarch64
#  板卡   : 正点原子 RK3588 8G+64G（Ubuntu 22.04 arm64）专项检查
#  版本   : V1.2（V1.1 基础上新增 OW2 型号与型号表；check_env.sh / check_env_V1.2.sh 保持不变）
#  分支   : ROS1 (catkin) 或 ROS2 (colcon / ament)
#  说明   : 只做"检查"和"报告"，默认不修改系统、不改仓库；
#           --fix 才会在用户确认后调用 apt 安装缺失的 deb 依赖。
#
#  用法   : bash check_env_V1.2.sh [选项]   （建议 chmod +x check_env_V1.2.sh）
#  帮助   : bash check_env_V1.2.sh --help
#  退出码 : 0=通过(WARN 可容忍)  1=存在 FAIL  3=参数/环境无法继续  2=用法错误
# ==============================================================================
set -uo pipefail

# ------------------------------ 默认参数 --------------------------------------
REPO=""
BRANCH=""                 # ros1 | ros2  (空 = 自动判断)
DO_BUILD=0
DO_NET=0
DO_FIX=0
ASSUME_YES=0
STRICT=0
QUIET=0
SKIP_CONFIG=0             # --ignore-config：跳过 config.yaml 内容检查（供调用方/安装脚本使用）
LIDAR_TYPE_OPT=""        # --lidar-type：按指定型号检查，覆盖 config.yaml 的 lidar_type（只读）
NO_COLOR_FLAG=0
JSON_OUT=""
LOG_OUT=""
LIDAR_IP=""
LIDAR_PORT=""
CHECK_TIMEOUT=2400        # --build 的超时秒数

PASS_CNT=0
WARN_CNT=0
FAIL_CNT=0
SKIP_CNT=0
RES=()
FAILED_ITEMS=()
FIXES=()
FIX_NOTES=()
TMPDIRS=()

# ------------------------------ 小工具 ----------------------------------------
have() { command -v "$1" >/dev/null 2>&1; }

have_exec() { [ -x "$1" ]; }

# ver_ge A B  →  A >= B ?
ver_ge() {
  [ "$1" = "$(printf '%s\n%s\n' "$1" "$2" | sort -V 2>/dev/null | tail -n 1)" ]
}

TMPD=""
# 在当前 shell 里创建临时目录：路径放在全局 TMPD，并登记到 TMPDIRS 供退出时清理。
# 注意不要写成 TMPD="$(mk_tmp)" —— 命令替换是子 shell，登记会丢失，临时目录就没人清理。
mk_tmp() {
  local d
  d="$(mktemp -d "${TMPDIR:-/tmp}/check_env.XXXXXX")" || return 1
  TMPD="$d"
  TMPDIRS+=("$d")
  return 0
}

cleanup() {
  local d base
  for d in ${TMPDIRS[@]+"${TMPDIRS[@]}"}; do
    [ -n "${d:-}" ] || continue
    [ -d "$d" ] || continue
    case "$d" in
      "${TMPDIR:-/tmp}/check_env."*) rm -rf -- "$d" ;;
      *) : ;;   # 不是本脚本创建的临时目录，绝不动它
    esac
  done
}
trap cleanup EXIT

usage() {
cat <<'EOF'
inno_lidar_ros 环境自检脚本

用法:
  bash check_env_V1.2.sh [选项]

选项:
  --repo PATH          仓库根目录（默认：当前目录 / 脚本所在目录中能找到 src/inno_lidar_ros 的那个）
  --ros1              目标分支为 ROS1(catkin)，Ubuntu 20.04 + Noetic
  --ros2              目标分支为 ROS2(colcon)，20.04 Foxy / 22.04 Humble / 24.04 Jazzy
                      （默认自动：已 source 的 ROS_DISTRO 优先，否则按系统版本推断）
  --build             额外做一次真实编译验证：把仓库复制到临时目录后执行 build_ros*.sh
                      （耗时数分钟，不修改原仓库；超时 --timeout 秒，默认 2400）
  --net               额外检查雷达连通性（ping + 同网段判断 + UDP 端口提示）
  --lidar-ip IP       覆盖 config.yaml 里的 check_lidar_ip（配合 --net）
  --lidar-port PORT   覆盖 config.yaml 里的 cloud_port（配合 --net）
  --timeout SEC       --build 的超时时间，默认 2400
  --fix               列出缺失的 apt 包并在确认后执行安装（需要 sudo + ROS 官方 apt 源）
  --yes               与 --fix 同用，跳过交互确认
  --strict            WARN 也当作失败（CI 用），退出码变为 1
  --quiet             只打印 FAIL / WARN
  --ignore-config     跳过 config.yaml 内容检查（配置由别处负责改写时用，例如一键安装脚本）
  --lidar-type TYPE   按指定型号检查（IFW192S / DY192 / OW2），覆盖 config.yaml 里的 lidar_type
  --json PATH         把结果写成 JSON 报告
  --log PATH          同时把完整输出写入日志文件
  --no-color          关闭彩色输出（也支持 NO_COLOR=1 环境变量）
  -h, --help          显示本帮助

示例:
  bash check_env_V1.2.sh                              # 最快的一次体检
  bash check_env_V1.2.sh --ros2                       # 按 ROS2 分支检查（22.04 Humble / arm64）
  bash check_env_V1.2.sh --ros1 --repo ~/ws_inno_lidar # 指定仓库路径（ros1 仅 amd64）
  bash check_env_V1.2.sh --build --json /tmp/report.json  # 深度检查并出 JSON 报告
  bash check_env_V1.2.sh --fix                        # 打印并安装缺失依赖

检查内容: 系统/架构 → 工具链 → ROS → libpcap/yaml-cpp → 仓库与预编译库 →
          config.yaml → （可选）真实编译 → （可选）雷达连通性
EOF
}

# ------------------------------ 参数解析 --------------------------------------
while [ $# -gt 0 ]; do
  case "$1" in
    --repo)      REPO="${2:-}"; shift; [ $# -gt 0 ] && shift ;;
    --ros1)      [ -n "$BRANCH" ] && [ "$BRANCH" != "ros1" ] && { echo "错误: --ros1 与 --ros2 不能同时使用" >&2; exit 2; }; BRANCH=ros1; shift ;;
    --ros2)      [ -n "$BRANCH" ] && [ "$BRANCH" != "ros2" ] && { echo "错误: --ros1 与 --ros2 不能同时使用" >&2; exit 2; }; BRANCH=ros2; shift ;;
    --build)     DO_BUILD=1; shift ;;
    --net)       DO_NET=1; shift ;;
    --lidar-ip)  LIDAR_IP="${2:-}"; shift; [ $# -gt 0 ] && shift ;;
    --lidar-port) LIDAR_PORT="${2:-}"; shift; [ $# -gt 0 ] && shift ;;
    --lidar-type) LIDAR_TYPE_OPT="${2:-}"; shift; [ $# -gt 0 ] && shift ;;
    --timeout)   CHECK_TIMEOUT="${2:-2400}"; shift; [ $# -gt 0 ] && shift ;;
    --fix)       DO_FIX=1; shift ;;
    --yes)       ASSUME_YES=1; shift ;;
    --strict)    STRICT=1; shift ;;
    --quiet)     QUIET=1; shift ;;
    --ignore-config) SKIP_CONFIG=1; shift ;;
    --json)      JSON_OUT="${2:-}"; shift; [ $# -gt 0 ] && shift ;;
    --log)       LOG_OUT="${2:-}"; shift; [ $# -gt 0 ] && shift ;;
    --no-color)  NO_COLOR_FLAG=1; shift ;;
    -h|--help)   usage; exit 0 ;;
    *) echo "错误: 未知参数 $1（用 --help 查看用法）" >&2; exit 2 ;;
  esac
done

# ------------------------------ 颜色 ------------------------------------------
C_GRN=""; C_RED=""; C_YEL=""; C_BLU=""; C_DIM=""; C_RST=""
if [ "$NO_COLOR_FLAG" = "0" ] && [ "${NO_COLOR:-}" = "" ] && [ -t 1 ] && [ -z "$LOG_OUT" ]; then
  C_GRN=$'\033[32m'; C_RED=$'\033[31m'; C_YEL=$'\033[33m'
  C_BLU=$'\033[36m'; C_DIM=$'\033[2m';  C_RST=$'\033[0m'
fi

if [ -n "$LOG_OUT" ]; then
  mkdir -p -- "$(dirname -- "$LOG_OUT")" 2>/dev/null || true
  exec > >(tee -a -- "$LOG_OUT") 2>&1
fi

# ------------------------------ 结果记录 --------------------------------------
print_line() {
  local s="$1" i="$2" d="${3:-}" c="" l="$1"
  case "$s" in
    PASS) c="$C_GRN"; l=" OK " ;;
    FAIL) c="$C_RED"; l="FAIL" ;;
    WARN) c="$C_YEL"; l="WARN" ;;
    SKIP) c="$C_DIM"; l="SKIP" ;;
    INFO) c="$C_BLU"; l="INFO" ;;
  esac
  if [ "$QUIET" = "1" ] && [ "$s" != "FAIL" ] && [ "$s" != "WARN" ]; then return 0; fi
  if [ -n "$d" ]; then
    printf '  %s[%s]%s %s %s· %s%s\n' "$c" "$l" "$C_RST" "$i" "$C_DIM" "$d" "$C_RST"
  else
    printf '  %s[%s]%s %s\n' "$c" "$l" "$C_RST" "$i"
  fi
}

record() {   # status group item detail
  local s="$1" g="$2" i="$3" d="${4:-}"
  RES+=("${s}"$'\x1f'"${g}"$'\x1f'"${i}"$'\x1f'"${d}")
  case "$s" in
    PASS) PASS_CNT=$((PASS_CNT+1)) ;;
    FAIL) FAIL_CNT=$((FAIL_CNT+1)); FAILED_ITEMS+=("${g} · ${i}${d:+  [$d]}") ;;
    WARN) WARN_CNT=$((WARN_CNT+1)) ;;
    SKIP) SKIP_CNT=$((SKIP_CNT+1)) ;;
  esac
  print_line "$s" "$i" "$d"
  return 0
}

section() {
  [ "$QUIET" = "1" ] && return 0
  printf '\n%s── %s ──%s\n' "$C_BLU" "$1" "$C_RST"
}

need_pkg() {   # apt包名 [说明]
  local p="$1" n="${2:-}" e
  for e in ${FIXES[@]+"${FIXES[@]}"}; do [ "$e" = "$p" ] && return 0; done
  FIXES+=("$p")
  [ -n "$n" ] && FIX_NOTES+=("$p    ($n)")
  return 0
}

# ------------------------------ 环境探测 --------------------------------------
if [ "$(uname -s 2>/dev/null || echo unknown)" != "Linux" ]; then
  echo "错误: 本脚本只支持 Linux（Ubuntu 20.04/22.04/24.04）。当前系统: $(uname -s 2>/dev/null || echo unknown)" >&2
  exit 3
fi

OS_ID="unknown"; OS_VER="unknown"; OS_PRETTY="unknown"
if [ -r /etc/os-release ]; then
  # shellcheck disable=SC1091
  . /etc/os-release
  OS_ID="${ID:-unknown}"; OS_VER="${VERSION_ID:-unknown}"; OS_PRETTY="${PRETTY_NAME:-unknown}"
fi

ARCH="$(uname -m 2>/dev/null || echo unknown)"
KREL="$(uname -r 2>/dev/null || echo unknown)"

# 仓库根目录
ROOT=""
resolve_repo() {
  local cand
  for cand in "$REPO" "$PWD" "$(cd "$(dirname "$0")" 2>/dev/null && pwd)"; do
    [ -n "${cand:-}" ] || continue
    [ -d "$cand" ] || continue
    if [ -f "$cand/src/inno_lidar_ros/CMakeLists.txt" ] && [ -d "$cand/src/inno_lidar_msg" ]; then
      printf '%s' "$cand"; return 0
    fi
  done
  return 1
}

if ROOT="$(resolve_repo)"; then
  :
else
  echo "错误: 未找到 inno_lidar_ros 仓库根目录（需包含 src/inno_lidar_ros 与 src/inno_lidar_msg）。" >&2
  echo "      请用 --repo PATH 指定，例如: bash check_env_V1.2.sh --repo ~/ws_inno_lidar/src/.." >&2
  exit 3
fi

installed_ros_dists() {
  local d
  for d in /opt/ros/*/; do
    [ -d "$d" ] || continue
    [ -f "${d}setup.bash" ] && basename "$d"
  done
}
DISTS_LIST="$(installed_ros_dists)"
DISTS_SPACE=" $(printf '%s' "$DISTS_LIST" | tr '\n' ' ') "

expected_distro() {   # 按 系统版本 + 分支 给出推荐发行版；空 = 不支持
  case "${OS_VER}/${1}" in
    20.04/ros1) printf 'noetic' ;;
    22.04/ros1|24.04/ros1) printf '' ;;
    20.04/ros2) printf 'foxy' ;;
    22.04/ros2) printf 'humble' ;;
    24.04/ros2) printf 'jazzy' ;;
    *) printf '' ;;
  esac
}

# 分支判定：--ros1/--ros2 > 已 source 的 ROS_DISTRO > /opt/ros 里已装的 > 系统默认
if [ -z "$BRANCH" ]; then
  case "${ROS_DISTRO:-}" in
    noetic|melodic|kinetic) BRANCH=ros1 ;;
    foxy|humble|iron|jazzy|rolling) BRANCH=ros2 ;;
    *)
      case "$OS_VER" in
        20.04)
          if [ -z "$DISTS_LIST" ]; then
            BRANCH=ros1
          elif [ "$(printf '%s' "$DISTS_LIST" | grep -cx 'noetic' || true)" = "1" ] && \
               [ "$(printf '%s' "$DISTS_LIST" | grep -cx 'foxy' || true)" = "0" ]; then
            BRANCH=ros1
          elif [ "$(printf '%s' "$DISTS_LIST" | grep -cx 'foxy' || true)" = "1" ] && \
               [ "$(printf '%s' "$DISTS_LIST" | grep -cx 'noetic' || true)" = "0" ]; then
            BRANCH=ros2
          else
            BRANCH=ros1     # 两者都装/都没装 → 默认 ROS1(Noetic)，可用 --ros2 切换
          fi
          ;;
        22.04|24.04) BRANCH=ros2 ;;
        *) BRANCH=ros2 ;;
      esac
      ;;
  esac
fi

EXPECTED="$(expected_distro "$BRANCH")"
ROS_DISTRO_EFF="${ROS_DISTRO:-}"
if [ -z "$ROS_DISTRO_EFF" ]; then
  if [ -n "$EXPECTED" ] && printf '%s' "$DISTS_SPACE" | grep -q " ${EXPECTED} "; then
    ROS_DISTRO_EFF="$EXPECTED"
  elif [ -n "$DISTS_LIST" ]; then
    ROS_DISTRO_EFF="$(printf '%s' "$DISTS_LIST" | head -n 1)"
  fi
fi

# ------------------------------ 报告头 ----------------------------------------
printf '%s\n' "inno_lidar_ros 环境自检 V1.2  ·  $(date -Iseconds 2>/dev/null || date)"
printf '%s\n' "  主机: $(hostname 2>/dev/null || echo -)   系统: ${OS_PRETTY}  内核: ${KREL}  架构: ${ARCH}"
printf '%s\n' "  仓库: ${ROOT}"
printf '%s\n' "  目标: ${BRANCH}  (推荐发行版: ${EXPECTED:-无官方支持})   当前 ROS_DISTRO: ${ROS_DISTRO:-未 source}"

# ==============================================================================
# 1. 系统与主机
# ==============================================================================
# ==============================================================================
# 雷达型号表 —— 新增型号只改这里（一行一个型号）
#   格式: 型号|标定目录|线数|说明|标定常规文件(逗号分隔，缺失只告警不阻断)
#   型号字符串必须与 data_types.hpp 的 StrToLidarType() 逐字一致
#   型号能否真正跑通还取决于预编译 libinno_driver.so 里有没有对应的 Decoder
# ==============================================================================
LIDAR_MODELS=(
  "IFW192S|ifw192s|192|192 线（FW192S / FW192A 也走这个类型）|ifw192s_azimuth_192x256.csv,ifw192s_elevation_192x256.csv,model_weights_no13.csv,near_filter.csv"
  "DY192|dy192|192|192 线双回波|ifw192s_c_256x192_fov120_azimuth_left.csv,ifw192s_c_256x192_fov120_azimuth_right.csv,ifw192s_c_256x192_fov120_elevation_left.csv,ifw192s_c_256x192_fov120_elevation_right.csv"
  "OW2|ow2|96|OW2 96 线（仓库 2026-12-10 起的提交才支持）|azimuth.csv,elevation.csv,lidar_type.csv"
)

# colcon 版本（只读本地，绝不联网）：colcon version-check 会逐个查 PyPI，网络受限时长时间卡住
colcon_ver() {
  local v=""
  if have python3; then
    v="$(timeout 5 python3 -c 'import colcon_core;print(colcon_core.__version__)' 2>/dev/null | head -n 1)"
  fi
  if [ -z "$v" ] && have dpkg-query; then
    v="$(timeout 5 dpkg-query -W -f='${Version}' python3-colcon-common-extensions 2>/dev/null)"
    [ -n "$v" ] && v="dpkg ${v}"
  fi
  if [ -n "$v" ]; then printf 'colcon %s（本地版本，未联网检查更新）' "$v"; else printf 'colcon 已安装（未能读取版本号）'; fi
}

model_row()   { local t="$1" r; for r in "${LIDAR_MODELS[@]}"; do [ "${r%%|*}" = "$t" ] && { printf '%s' "$r"; return 0; }; done; return 1; }
model_field() { local row; row="$(model_row "$1")" || return 1; printf '%s' "$row" | awk -F'|' -v n="$2" '{print $n}'; }
model_names() { local r out=""; for r in "${LIDAR_MODELS[@]}"; do out="$out ${r%%|*}"; done; printf '%s' "${out# }"; }

section "1. 系统与主机"

if [ "$(id -u 2>/dev/null || echo 1)" = "0" ]; then
  record WARN 系统 "正以 root / sudo 运行" "本脚本不需要 root，会把 HOME/PATH 换成 root 的，容易看不到你的 ROS 与 colcon；请用普通用户重跑（--fix 需要提权时脚本内部自己 sudo）"
fi

case "$OS_VER" in
  20.04|22.04|24.04)
    if [ "$OS_ID" = "ubuntu" ]; then
      record PASS 系统 "操作系统受支持" "${OS_PRETTY}"
    else
      record WARN 系统 "非 Ubuntu 发行版（${OS_ID} ${OS_VER}）" "脚本按 Ubuntu 适配，结论仅供参考"
    fi
    ;;
  *)
    if [ "$OS_ID" = "ubuntu" ]; then
      record FAIL 系统 "Ubuntu ${OS_VER} 不在适配范围" "仅适配 20.04 / 22.04 / 24.04"
    else
      record FAIL 系统 "系统不在适配范围" "${OS_ID} ${OS_VER}，需 Ubuntu 20.04/22.04/24.04"
    fi
    ;;
esac

case "$ARCH" in
  x86_64|aarch64)
    record PASS 系统 "CPU 架构受支持" "${ARCH} → 预编译库 third_party/inno_driver/lib/${ARCH}"
    ;;
  *)
    record FAIL 系统 "CPU 架构不受支持" "${ARCH}（仓库只提供 x86_64 / aarch64 预编译 .so）"
    ;;
esac

# --- 板卡画像（aarch64 / RK3588 专项；x86 上读不到属正常） --------------------
PROCROOT="${INNO_PROC_ROOT:-/proc}"
SYSROOT="${INNO_SYS_ROOT:-/sys}"
DT_MODEL=""
if [ -r "$PROCROOT/device-tree/model" ]; then
  DT_MODEL="$(tr -d '\0' < "$PROCROOT/device-tree/model" 2>/dev/null | tr -s ' ' | sed 's/^ //; s/ $//')"
fi
if [ "$ARCH" = "aarch64" ]; then
  case "$DT_MODEL" in
    "")                       record SKIP 系统 "板卡型号（device-tree）" "读不到 ${PROCROOT}/device-tree/model（容器/虚拟机？板端专项检查受限）" ;;
    *[Rr][Kk]3588*)           record INFO 系统 "板卡型号" "${DT_MODEL}（Rockchip RK3588：4×Cortex-A76 + 4×Cortex-A55）" ;;
    *)                        record INFO 系统 "板卡型号" "${DT_MODEL}" ;;
  esac
  case "$DT_MODEL" in
    *ATK*|*atk*|*Alientek*|*alientek*|*正点原子*)
      record INFO 系统 "板卡厂商" "正点原子 ATK 系列 RK3588（8GB 内存 / 64GB eMMC 版本适用本脚本）" ;;
  esac
fi

KMM="${KREL%%-*}"
if ver_ge "$KMM" 5.4; then
  record PASS 系统 "内核版本满足要求" "${KREL}（≥5.4，UDP 收包能力正常）"
else
  record WARN 系统 "内核版本偏低" "${KREL}（建议 ≥5.4）"
fi

GLIBC_V="$(getconf GNU_LIBC_VERSION 2>/dev/null | awk '{print $NF}')"
if [ -z "${GLIBC_V:-}" ]; then
  LDD_LINE="$(ldd --version 2>/dev/null | head -n 1)"
  case "$LDD_LINE" in
    *GLIBC*|*glibc*|*"GNU C Library"*) GLIBC_V="$(printf '%s' "$LDD_LINE" | awk '{print $NF}')" ;;
    *) GLIBC_V="" ;;
  esac
fi
case "${GLIBC_V:-}" in
  2.*)
    if ver_ge "$GLIBC_V" 2.31; then
      record PASS 系统 "glibc 版本" "${GLIBC_V}（与预编译 .so 兼容性较好）"
    else
      record WARN 系统 "glibc 版本偏低" "${GLIBC_V}；预编译 libinno_driver.so 若在老版本上编译可能报 GLIBC_x.x not found"
    fi ;;
  "")
    record SKIP 系统 "无法读取 glibc 版本" "getconf / ldd 均不可用" ;;
  *)
    record SKIP 系统 "glibc 版本不可信，跳过比较" "读到的值: ${GLIBC_V}（非 2.x，可能是非 glibc 环境）" ;;
esac

CPU_N="$(nproc 2>/dev/null || echo 0)"
MEM_GB="$(awk '/MemTotal/ {printf "%.1f", $2/1048576}' "$PROCROOT/meminfo" 2>/dev/null || echo 0)"
if [ "$ARCH" = "aarch64" ]; then
  if awk -v c="${CPU_N:-0}" -v m="$MEM_GB" 'BEGIN{exit !(c>=6 && m>=6.5)}'; then
    record PASS 系统 "CPU / 内存（板端）" "${CPU_N} 核 / ${MEM_GB} GB（满足 RK3588 8+64G 的编译需求）"
  else
    record WARN 系统 "CPU / 内存低于板端预期" "${CPU_N} 核 / ${MEM_GB} GB（8+64G 版应为 8 核 / ~7.4GB；4G 版请把并行度降到 2~3）"
  fi
elif [ "${CPU_N:-0}" -ge 4 ] 2>/dev/null && [ "$(awk -v m="$MEM_GB" 'BEGIN{print (m>=4)?1:0}')" = "1" ]; then
  record PASS 系统 "CPU / 内存" "${CPU_N} 核 / ${MEM_GB} GB"
else
  record WARN 系统 "CPU / 内存偏低" "${CPU_N} 核 / ${MEM_GB} GB（建议 ≥4 核、≥4GB，否则 LTO 编译会很慢）"
fi

DISK_GB="$(df -Pk "$ROOT" 2>/dev/null | awk 'NR==2 {printf "%d", $4/1048576}')"
if [ -n "${DISK_GB:-}" ] && [ "$DISK_GB" -ge 5 ] 2>/dev/null; then
  record PASS 系统 "仓库所在分区剩余空间" "${DISK_GB} GB"
else
  record WARN 系统 "剩余空间偏小" "${DISK_GB:-?} GB（编译产物 + 预编译库，建议 ≥5GB）"
fi

case "$ROOT" in
  *" "*)
    record WARN 系统 "仓库路径包含空格" "${ROOT}；catkin/colcon 对含空格路径易出问题，建议换路径" ;;
esac

# ==============================================================================
# 2. 基础工具链
# ==============================================================================
section "2. 基础工具链"

if have gcc && have g++; then
  GCC_V="$(g++ -dumpversion 2>/dev/null || echo '?')"
  if ver_ge "$GCC_V" 7; then
    record PASS 工具链 "gcc / g++ 可用" "g++ ${GCC_V}"
  else
    record FAIL 工具链 "gcc 版本过低" "g++ ${GCC_V}（需 C++14，建议 ≥9）"
    need_pkg build-essential "GCC/G++ 与 make"
  fi
else
  record FAIL 工具链 "gcc / g++ 缺失" "仓库为 C++14/17 工程，必须先装编译工具链"
  need_pkg build-essential "GCC/G++ 与 make"
fi

# C++17 实测（ROS2 humble/jazzy 要求 C++17，inno_tool.hpp 用到 <filesystem>）
if have g++; then
  TTMP=""
  mk_tmp && TTMP="$TMPD"
  if [ -z "$TTMP" ]; then
    record WARN 工具链 "无法创建临时目录，跳过 C++17 实测" "mktemp 失败，请检查 TMPDIR 权限"
  else
    cat > "$TTMP/t.cpp" <<'CPPEOF'
#include <filesystem>
#include <cstdio>
int main() { auto p = std::filesystem::path("ok"); printf("%s\n", p.c_str()); return 0; }
CPPEOF
    if g++ -std=c++17 "$TTMP/t.cpp" -o "$TTMP/t" >/dev/null 2>&1; then
      record PASS 工具链 "C++17 编译链路通畅" "std::filesystem 可编译链接（inno_tool.hpp 需要）"
    else
      record FAIL 工具链 "C++17 编译失败" "g++ 不支持 -std=c++17 或 <filesystem> 未链接（老 GCC 需 -lstdc++fs）"
    fi
  fi
fi

if have cmake; then
  CMV="$(cmake --version 2>/dev/null | head -n 1 | awk '{print $3}')"
  if ver_ge "$CMV" 3.8; then
    if [ "$BRANCH" = "ros2" ]; then
      if ver_ge "$CMV" 3.22; then
        record PASS 工具链 "cmake 版本" "${CMV}（满足 colcon / ament 要求）"
      else
        record WARN 工具链 "cmake 版本偏低" "${CMV}（仓库最低 3.8，但 ROS2 humble/jazzy 建议 ≥3.22）"
        need_pkg cmake
      fi
    else
      record PASS 工具链 "cmake 版本" "${CMV}（≥3.8，满足仓库要求）"
    fi
  else
    record FAIL 工具链 "cmake 版本过低" "${CMV}（仓库 cmake_minimum_required 为 3.8）"
    need_pkg cmake
  fi
else
  record FAIL 工具链 "cmake 缺失" ""
  need_pkg cmake
fi

if have make; then
  record PASS 工具链 "make 可用" "$(make --version 2>/dev/null | head -n 1)"
else
  record FAIL 工具链 "make 缺失" "catkin_make / colcon 依赖 make"
  need_pkg build-essential
fi

if have pkg-config; then
  record PASS 工具链 "pkg-config 可用" "$(pkg-config --version 2>/dev/null)"
else
  record FAIL 工具链 "pkg-config 缺失" "CMakeLists 里 find_package(PkgConfig REQUIRED) + pkg_check_modules(PCAP REQUIRED) 会直接失败"
  need_pkg pkg-config
fi

if have python3; then
  PYV="$(python3 -c 'import sys; print("%d.%d" % sys.version_info[:2])' 2>/dev/null || echo '?')"
  if ver_ge "$PYV" 3.8; then
    record PASS 工具链 "python3 可用" "${PYV}"
  else
    record FAIL 工具链 "python3 版本过低" "${PYV}（colcon / rosidl 需要 ≥3.8）"
  fi
else
  record FAIL 工具链 "python3 缺失" "ROS2 编译与 launch 依赖 python3"
  need_pkg python3
fi

if have git; then
  record PASS 工具链 "git 可用" "$(git --version 2>/dev/null)"
else
  record WARN 工具链 "git 缺失" "无法拉取/更新仓库"
  need_pkg git
fi

# ==============================================================================
# 3. ROS 环境
# ==============================================================================
ros_pkg_present() {   # $1=包名，按当前分支判断（ROS_PACKAGE_PATH / AMENT_PREFIX_PATH 是冒号分隔，必须改 IFS）
  local p="$1" d oldifs
  if [ "$BRANCH" = "ros1" ]; then
    if have rospack && rospack find "$p" >/dev/null 2>&1; then return 0; fi
    oldifs="$IFS"; IFS=':'
    for d in ${ROS_PACKAGE_PATH:-}; do
      [ -n "$d" ] || continue
      if [ -f "${d%/}/${p}/package.xml" ]; then IFS="$oldifs"; return 0; fi
    done
    IFS="$oldifs"
  else
    oldifs="$IFS"; IFS=':'
    for d in ${AMENT_PREFIX_PATH:-}; do
      [ -n "$d" ] || continue
      if [ -f "${d%/}/share/${p}/package.xml" ]; then IFS="$oldifs"; return 0; fi
    done
    IFS="$oldifs"
  fi
  for d in /opt/ros/*/"share/$p"/package.xml; do
    [ -f "$d" ] && return 0
  done
  return 1
}

section "3. ROS 环境（分支 ${BRANCH}）"

if [ -n "${ROS_DISTRO:-}" ] && [ -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
  record PASS ROS "ROS 环境已 source" "ROS_DISTRO=${ROS_DISTRO}  ROS_VERSION=${ROS_VERSION:-?}"
else
  record WARN ROS "当前 shell 未 source ROS 环境" "先 source /opt/ros/<distro>/setup.bash；本脚本会兜底扫描 /opt/ros 目录继续检查"
fi

if [ -z "$DISTS_LIST" ]; then
  record FAIL ROS "/opt/ros 下没有任何 ROS 安装" "安装命令见 README；ROS1=Noetic / ROS2=Foxy·Humble·Jazzy"
else
  record INFO ROS "/opt/ros 下已安装" "$(printf '%s' "$DISTS_LIST" | tr '\n' ' ')"
fi

if [ -z "$EXPECTED" ]; then
  if [ "$BRANCH" = "ros1" ]; then
    record FAIL ROS "${OS_VER} 上没有官方 ROS1 发行版" "ROS1 Noetic 官方只支持到 20.04；22.04/24.04 请走 ROS2，或用 20.04 容器（ros:noetic）"
  else
    record FAIL ROS "无法确定 ${OS_VER} 上应使用的 ROS2 发行版" "官方对应关系为 20.04→foxy / 22.04→humble / 24.04→jazzy"
  fi
elif [ -n "${ROS_DISTRO:-}" ]; then
  if [ "$ROS_DISTRO" = "$EXPECTED" ]; then
    record PASS ROS "ROS 发行版与系统匹配" "${OS_VER} → ${ROS_DISTRO}"
  else
    if printf '%s' "$DISTS_SPACE" | grep -q " ${EXPECTED} "; then
      record WARN ROS "当前 source 的是 ${ROS_DISTRO}" "本系统推荐 ${EXPECTED}（/opt/ros/${EXPECTED} 已安装，切换后重新运行）"
    else
      record FAIL ROS "当前 source 的是 ${ROS_DISTRO}，且没有安装 ${EXPECTED}" "本系统推荐 ${EXPECTED}"
    fi
  fi
else
  if printf '%s' "$DISTS_SPACE" | grep -q " ${EXPECTED} "; then
    record PASS ROS "已安装推荐发行版 ${EXPECTED}" "尚未 source：source /opt/ros/${EXPECTED}/setup.bash"
  else
    record FAIL ROS "未安装推荐发行版 ${EXPECTED}" "${OS_VER} 对应 ${EXPECTED}"
  fi
fi

if [ "$BRANCH" = "ros1" ]; then
  if have catkin_make || { [ -n "$ROS_DISTRO_EFF" ] && [ -x "/opt/ros/${ROS_DISTRO_EFF}/bin/catkin_make" ]; }
  then
    record PASS ROS "catkin_make 可用" "ROS1 构建工具就绪"
  else
    record FAIL ROS "catkin_make 不可用" "ROS1 分支必须用 catkin_make（由 ros-<distro>-catkin 提供）"
    [ -n "$ROS_DISTRO_EFF" ] && need_pkg "ros-${ROS_DISTRO_EFF}-catkin" "ROS1 构建工具"
  fi
else
  if have colcon || [ -x "${HOME}/.local/bin/colcon" ]; then
    record PASS ROS "colcon 可用" "$(colcon_ver)"
  else
    record FAIL ROS "colcon 不可用" "ROS2 分支用 colcon build（python3-colcon-common-extensions）"
    need_pkg python3-colcon-common-extensions "提供 colcon 命令"
  fi
fi

# 依赖包（依据 package_ros1.xml / package_ros2.xml 与两个 CMakeLists.txt）
ROS1_PKGS=(catkin roscpp roslib sensor_msgs std_msgs message_generation message_runtime)
ROS2_PKGS=(rclcpp sensor_msgs std_msgs geometry_msgs ament_cmake rosidl_default_generators rosidl_default_runtime launch_ros)
if [ "$BRANCH" = "ros1" ]; then
  NEED_PKGS=("${ROS1_PKGS[@]}")
  OPT_PKGS=(rviz)
else
  NEED_PKGS=("${ROS2_PKGS[@]}")
  OPT_PKGS=(rviz2)
fi

for p in "${NEED_PKGS[@]}"; do
  if ros_pkg_present "$p"; then
    record PASS ROS "依赖包 ${p}" "已就绪"
  else
    record FAIL ROS "依赖包 ${p} 缺失" "apt: ros-${ROS_DISTRO_EFF:-<distro>}-${p//_/-}"
    [ -n "$ROS_DISTRO_EFF" ] && need_pkg "ros-${ROS_DISTRO_EFF}-${p//_/-}" "ROS 依赖包 ${p}"
  fi
done

for p in "${OPT_PKGS[@]}"; do
  if ros_pkg_present "$p"; then
    record PASS ROS "可选包 ${p}" "launch 里的可视化节点可直接使用"
  else
    record WARN ROS "可选包 ${p} 缺失" "ros${BRANCH#ros}_start 会同时启动可视化节点；无显示环境下可忽略或删掉该行 launch"
    [ -n "$ROS_DISTRO_EFF" ] && need_pkg "ros-${ROS_DISTRO_EFF}-${p//_/-}" "launch 依赖的可视化包"
  fi
done

if have rosdep; then
  record PASS ROS "rosdep 可用" "$(rosdep --version 2>/dev/null | head -n 1)"
else
  record WARN ROS "rosdep 不可用" "无法用 rosdep install 自动补依赖；可 apt 手动安装"
  need_pkg python3-rosdep "ROS 依赖解析工具"
fi

if [ "$BRANCH" = "ros1" ]; then
  if have rosversion; then
    RSV="$(rosversion -d 2>/dev/null || echo '?')"
    record INFO ROS "rosversion -d" "${RSV}"
  fi
else
  record INFO ROS "ROS_VERSION / RMW" "ROS_VERSION=${ROS_VERSION:-未设置} RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-默认}"
fi

# ==============================================================================
# 4. 第三方库（libpcap / yaml-cpp）
# ==============================================================================
pcap_runtime_pkg() {
  case "$OS_VER" in
    24.04) printf 'libpcap0.8t64' ;;   # noble 的 time_t 过渡包名
    *)     printf 'libpcap0.8' ;;
  esac
}

section "4. 第三方库（libpcap / yaml-cpp）"

if have pkg-config; then
  if pkg-config --exists libpcap 2>/dev/null; then
    record PASS 第三方库 "libpcap 开发包（pkg-config 可识别）" "libpcap $(pkg-config --modversion libpcap 2>/dev/null)"
  else
    record FAIL 第三方库 "libpcap 开发包缺失" "找不到 libpcap.pc；CMake 的 pkg_check_modules(PCAP REQUIRED libpcap) 会失败"
    need_pkg libpcap-dev "提供 pcap.h 与 libpcap.pc"
  fi
fi

PCAP_H=""
[ -f /usr/include/pcap.h ] && PCAP_H=/usr/include/pcap.h
[ -z "$PCAP_H" ] && [ -f /usr/include/pcap/pcap.h ] && PCAP_H=/usr/include/pcap/pcap.h
if [ -n "$PCAP_H" ]; then
  record PASS 第三方库 "libpcap 头文件存在" "$PCAP_H"
else
  record FAIL 第三方库 "libpcap 头文件缺失" "编译 pcap 回放功能需要 /usr/include/pcap.h"
  need_pkg libpcap-dev "提供 pcap.h 与 libpcap.pc"
fi

PCAP_RT="$(ldconfig -p 2>/dev/null | grep -m1 'libpcap\.so' | awk '{print $1}')"
if [ -n "${PCAP_RT:-}" ]; then
  record PASS 第三方库 "libpcap 运行时库存在" "$PCAP_RT（预编译 libinno_driver.so 的 NEEDED 依赖）"
else
  record FAIL 第三方库 "libpcap 运行时库缺失" "ldd libinno_driver.so 会报 libpcap.so.0.8 => not found"
  need_pkg "$(pcap_runtime_pkg)" "运行时 .so"
fi

YAML_H=""
[ -f /usr/include/yaml-cpp/yaml.h ] && YAML_H=/usr/include/yaml-cpp/yaml.h
YAML_LIB="$(ldconfig -p 2>/dev/null | grep -m1 'libyaml-cpp\.so' | awk '{print $1}')"
YAML_CMAKE="$(ls /usr/lib/*/cmake/yaml-cpp/yaml-cpp-config.cmake 2>/dev/null | head -n 1)"
if [ -n "$YAML_H" ] && [ -n "${YAML_LIB:-}" ]; then
  record PASS 第三方库 "yaml-cpp 开发包可用" "${YAML_H} + ${YAML_LIB}"
else
  detail=""
  [ -z "$YAML_H" ] && detail="缺 /usr/include/yaml-cpp/yaml.h"
  [ -z "${YAML_LIB:-}" ] && detail="${detail:+$detail；}缺 libyaml-cpp.so"
  record FAIL 第三方库 "yaml-cpp 开发包缺失" "${detail}（CMake 的 find_package(yaml-cpp REQUIRED) 会失败）"
  need_pkg libyaml-cpp-dev "提供 yaml-cpp 头文件与库"
fi
if [ -n "${YAML_CMAKE:-}" ]; then
  record PASS 第三方库 "yaml-cpp 的 CMake config 存在" "$YAML_CMAKE"
else
  record WARN 第三方库 "未找到 yaml-cpp-config.cmake" "find_package(yaml-cpp) 可能退化为 FindYAML_CPP 模块，装 libyaml-cpp-dev 更稳"
fi

record SKIP 第三方库 "boost 不需要" "inno_driver/common/inno_tool.hpp 未被任何源码 include；若后续改动引用它，需补 libboost-filesystem-dev"

# ==============================================================================
# 5. 仓库结构与预编译库
# ==============================================================================
section "5. 仓库结构与预编译库"

for f in "src/inno_lidar_ros/CMakeLists.txt" "src/inno_lidar_msg/CMakeLists.txt" \
         "src/inno_lidar_msg/msg/DeviceStatus.msg" "src/inno_lidar_ros/config/config.yaml"; do
  if [ -f "$ROOT/$f" ]; then
    record PASS 仓库 "存在 $f" ""
  else
    record FAIL 仓库 "缺少 $f" "仓库不完整或不是 inno_lidar_ros"
  fi
done

LIBDIR="$ROOT/src/inno_lidar_ros/third_party/inno_driver/lib/${ARCH}"
if [ -d "$LIBDIR" ]; then
  record PASS 仓库 "预编译库目录匹配架构" "third_party/inno_driver/lib/${ARCH}"
else
  record FAIL 仓库 "缺少与 ${ARCH} 匹配的预编译库" "${LIBDIR} 不存在（只有 x86_64 / aarch64）"
fi

SO_DRIVER="$LIBDIR/libinno_driver.so"
SO_MULTI="$LIBDIR/libmulti_driver.so"
for so in "$SO_DRIVER" "$SO_MULTI"; do
  [ -d "$LIBDIR" ] || break
  n="$(basename "$so")"
  if [ -f "$so" ]; then
    sz="$(stat -c '%s' "$so" 2>/dev/null || echo 0)"
    if [ "$sz" -ge 100000 ] 2>/dev/null; then
      record PASS 仓库 "${n} 存在" "$((sz/1024)) KB"
    else
      record FAIL 仓库 "${n} 疑似 Git LFS 指针 / 被截断" "仅 ${sz} 字节，重新 git lfs pull 或完整 clone"
    fi
  else
    record FAIL 仓库 "${n} 缺失" "${LIBDIR}/ 下没有该库"
  fi
done

elf_machine() {
  local f="$1"
  if have readelf; then
    readelf -h "$f" 2>/dev/null | awk -F: '/Machine/ {gsub(/^[ \t]+/, "", $2); print $2; exit}'
  elif have python3; then
    python3 - "$f" <<'PYEOF'
import struct, sys
with open(sys.argv[1], 'rb') as fh:
    head = fh.read(20)
if head[:4] != b'\x7fELF':
    print('NOT-ELF'); raise SystemExit
mach = struct.unpack('<H', head[18:20])[0]
print({0x3e: 'Advanced Micro Devices X86-64', 0xb7: 'AArch64', 0x03: 'Intel 80386', 0x28: 'ARM'}.get(mach, 'unknown-0x%x' % mach))
PYEOF
  else
    printf ''
  fi
}

if [ -f "$SO_DRIVER" ]; then
  MACH="$(elf_machine "$SO_DRIVER")"
  case "${ARCH}/${MACH}" in
    x86_64/"Advanced Micro Devices X86-64") record PASS 仓库 "libinno_driver.so 为 x86-64 ELF" "架构与主机一致" ;;
    aarch64/AArch64)                          record PASS 仓库 "libinno_driver.so 为 AArch64 ELF" "架构与主机一致" ;;
    */"")                                     record SKIP 仓库 "无法解析 ELF 架构" "readelf / python3 均不可用" ;;
    *)                                        record FAIL 仓库 "预编译库架构与主机不符" "主机 ${ARCH}，库内 ELF machine = ${MACH}" ;;
  esac
fi

# --- ARM 专项：CMake 架构分支 / 预编译库的 glibc 需求 --------------------------
if [ "$ARCH" = "aarch64" ]; then
  CMAKE_FILE="$ROOT/src/inno_lidar_ros/CMakeLists.txt"
  if grep -q 'MATCHES "aarch64"' "$CMAKE_FILE" 2>/dev/null; then
    record PASS 仓库 "CMake 架构分支认 aarch64" 'CMakeLists.txt: if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")'
  else
    record FAIL 仓库 "CMakeLists 没有 aarch64 分支" "会静默回退到 x86_64 预编译库，ARM 上链接必然失败（检查 CMakeLists 架构那几行是否被改过）"
  fi

  case "${CMAKE_SYSTEM_PROCESSOR:-}" in
    ""|aarch64) ;;
    *) record WARN 仓库 "环境变量 CMAKE_SYSTEM_PROCESSOR=${CMAKE_SYSTEM_PROCESSOR}" "它会覆盖 CMake 的自动探测，导致误链 x86_64 库；编译前请 unset" ;;
  esac

  if [ -f "$SO_DRIVER" ]; then
    SO_GLIBC="$( (LC_ALL=C grep -a -o 'GLIBC_2\.[0-9]\+' "$SO_DRIVER" 2>/dev/null || true) | sort -uV | tail -n 1 | sed 's/GLIBC_//')"
    if [ -n "${SO_GLIBC:-}" ]; then
      case "${GLIBC_V:-}" in
        2.*)
          if ver_ge "$GLIBC_V" "$SO_GLIBC"; then
            record PASS 仓库 "预编译库 glibc 需求满足" "库内最高符号版本 GLIBC_${SO_GLIBC} ≤ 主机 glibc ${GLIBC_V}"
          else
            record FAIL 仓库 "预编译库要求的 glibc 比主机新" "库内最高符号版本 GLIBC_${SO_GLIBC} > 主机 glibc ${GLIBC_V}（运行时会报 version not found）"
          fi ;;
        *) record SKIP 仓库 "glibc 版本未知，跳过比较" "预编译库需要 GLIBC_${SO_GLIBC}" ;;
      esac
    else
      record SKIP 仓库 "读不到预编译库的 glibc 版本" "库内没有 GLIBC 符号版本字符串"
    fi
  fi
fi

if [ -f "$SO_DRIVER" ] && have ldd; then
  MISS_SO="$(ldd "$SO_DRIVER" 2>/dev/null | grep 'not found' | awk '{print $1}' | tr '\n' ' ')"
  if [ -n "${MISS_SO// /}" ]; then
    record FAIL 仓库 "预编译库存在未解析的依赖" "缺少: ${MISS_SO}"
    case "$MISS_SO" in *libpcap*) need_pkg "$(pcap_runtime_pkg)" "运行时 .so" ;; esac
  else
    record PASS 仓库 "预编译库依赖全部可解析" "ldd 无 not found"
  fi
fi

for f in "src/inno_lidar_ros/launch/ros1_start.launch" "src/inno_lidar_ros/launch/ros2_start.launch.py" \
         "src/inno_lidar_ros/rviz/rviz.rviz" "src/inno_lidar_ros/rviz/rviz2.rviz"; do
  [ -f "$ROOT/$f" ] && record PASS 仓库 "存在 $f" "" || record WARN 仓库 "缺少 $f" "launch/rviz 相关功能会受影响"
done

# 构建方式（COMPILE_METHOD）与分支一致性
if [ "$BRANCH" = "ros1" ]; then METHOD=CATKIN; else METHOD=COLCON; fi
BAD_METHOD=""
for f in "src/inno_lidar_ros/CMakeLists.txt" "src/inno_lidar_msg/CMakeLists.txt"; do
  m="$(grep -m1 -oE 'set\(COMPILE_METHOD [A-Z]+\)' "$ROOT/$f" 2>/dev/null | sed -E 's/.* ([A-Z]+)\)/\1/')"
  [ "${m:-}" = "$METHOD" ] || BAD_METHOD="${BAD_METHOD}${f}(${m:-未设置}) "
done
if [ -z "$BAD_METHOD" ]; then
  record PASS 仓库 "COMPILE_METHOD 与 ${BRANCH} 分支一致" "两个 CMakeLists 均为 ${METHOD}"
else
  record WARN 仓库 "COMPILE_METHOD 与当前分支不一致" "${BAD_METHOD}→ 期望 ${METHOD}；build_ros*.sh 会自动改，手动编译需自行改动"
fi

for pair in "ros1:package_ros1.xml" "ros2:package_ros2.xml"; do
  b="${pair%%:*}"; f="${pair#*:}"
  [ "$b" = "$BRANCH" ] || continue
  if [ -f "$ROOT/src/inno_lidar_ros/$f" ]; then
    if [ -f "$ROOT/src/inno_lidar_ros/package.xml" ] && \
       diff -q "$ROOT/src/inno_lidar_ros/package.xml" "$ROOT/src/inno_lidar_ros/$f" >/dev/null 2>&1; then
      record PASS 仓库 "package.xml 已是 ${b} 版本" ""
    else
      record WARN 仓库 "package.xml 尚未切换到 ${b}" "cp src/inno_lidar_ros/${f} src/inno_lidar_ros/package.xml（build_ros*.sh 会自动做）"
    fi
  else
    record FAIL 仓库 "缺少 ${f}" "无法切换 ${b} 构建"
  fi
done

# ==============================================================================
# 6. 配置文件 config.yaml
# ==============================================================================
cfg_get() {   # key file —— 取 yaml 顶层/嵌套同名键的第一个值，剥掉行尾注释
  local k="$1" f="$2"
  [ -r "$f" ] || return 0
  sed -nE "s/^[[:space:]]*${k}:[[:space:]]*(.*)$/\1/p" "$f" 2>/dev/null | head -n 1 \
    | awk '{ v=$0; ci=0;
             for (i=1;i<=length(v);i++) { ch=substr(v,i,1);
               if (ch=="#" && (i==1 || substr(v,i-1,1)==" " || substr(v,i-1,1)=="\t")) { ci=i; break } }
             if (ci>0) v=substr(v,1,ci-1);
             gsub(/[ \t]+$/,"",v); gsub(/^[ \t]+/,"",v);
             printf "%s", v }'
}

section "6. 配置文件 config.yaml"

CFG="$ROOT/src/inno_lidar_ros/config/config.yaml"
if [ "$SKIP_CONFIG" = "1" ]; then
  record SKIP 配置 "跳过 config.yaml 内容检查" "--ignore-config"
else
if [ -f "$CFG" ]; then
  record PASS 配置 "config.yaml 存在" "$CFG"
else
  record FAIL 配置 "config.yaml 缺失" "节点启动时会 YAML::LoadFile 失败并直接返回 -1"
fi

if [ -f "$CFG" ]; then
  LIDAR_TYPE="$(cfg_get lidar_type "$CFG")"
  MSG_SRC="$(cfg_get msg_source "$CFG")"
  PCAP="$(cfg_get pcap_file "$CFG")"
  CALIB="$(cfg_get calibrate_folder "$CFG")"
  DEV_CALIB="$(cfg_get is_device_load_calibration "$CFG")"
  IP_CFG="$(cfg_get check_lidar_ip "$CFG")"
  PORT_CFG="$(cfg_get cloud_port "$CFG")"

  if [ -n "$LIDAR_TYPE_OPT" ]; then
    LIDAR_TYPE="$(printf '%s' "$LIDAR_TYPE_OPT" | tr '[:lower:]' '[:upper:]')"
    record INFO 配置 "lidar_type" "${LIDAR_TYPE}（--lidar-type 覆盖 config.yaml）"
  else
    record INFO 配置 "lidar_type" "${LIDAR_TYPE:-未配置}"
  fi

  # 型号 → 标定目录 / 线数 / 常规文件，统一查 LIDAR_MODELS 表
  TYPE_U="$(printf '%s' "${LIDAR_TYPE:-}" | tr '[:lower:]' '[:upper:]')"
  case "$TYPE_U" in
    FW192S|FW192A|FW192SB)
      record WARN 配置 "lidar_type=${TYPE_U} 不是驱动接受的字符串" \
        "StrToLidarType 只认 $(model_names)；该值启动即 exit(-1)，应改成 IFW192S（沿用 ifw192s 标定）"
      TYPE_U="IFW192S" ;;
  esac

  if [ -z "${TYPE_U:-}" ]; then
    record FAIL 配置 "lidar_type 未配置" "yamlReadAbort 会直接 exit(-1)"
  elif MROW="$(model_row "$TYPE_U")"; then
    MDIR="$(model_field "$TYPE_U" 2)"
    MLASER="$(model_field "$TYPE_U" 3)"
    MREQ="$(model_field "$TYPE_U" 5)"
    record PASS 配置 "型号 ${TYPE_U} 在支持列表内" "$(model_field "$TYPE_U" 4)；线数 ${MLASER}"

    # (1) 源码层：data_types.hpp 的 StrToLidarType 认不认这个字符串
    DTH="$ROOT/src/inno_lidar_ros/third_party/inno_driver/inno_driver/msg/data_types.hpp"
    if [ -f "$DTH" ]; then
      if grep -qE "type == \"${TYPE_U}\"" "$DTH" 2>/dev/null; then
        record PASS 配置 "源码 StrToLidarType 支持 ${TYPE_U}" "data_types.hpp 有对应分支"
      else
        record FAIL 配置 "源码不认识型号 ${TYPE_U}" \
          "data_types.hpp 的 StrToLidarType 没有该分支，节点启动时会打印 Wrong lidar type 后 exit(-1)；请更新仓库到含该型号的提交"
      fi
    else
      record SKIP 配置 "找不到 data_types.hpp" "third_party/inno_driver 可能不完整"
    fi

    # (2) 二进制层：预编译 .so 里有没有该型号的 Decoder
    #     两个坑，都会误报"不含"：
    #     a) `strings ... | grep -q` + set -o pipefail：grep 命中即退出 → strings 收 SIGPIPE(141)
    #        → 整条管道判失败。库明明有该型号也报不含。
    #     b) 不同 binutils 的 strings 对 .so 可见字符的判定不一致，某些版本对该库输出为空。
    #     所以：直接在二进制里搜字节，用 grep -o 输出所有命中行，wc 读完输入（不会 SIGPIPE）。
    SOF="${LIBDIR:-$ROOT/src/inno_lidar_ros/third_party/inno_driver/lib/${ARCH}}/libinno_driver.so"
    if [ ! -f "$SOF" ]; then
      record SKIP 配置 "预编译库不存在，跳过型号支持检查" "$SOF"
    else
      SO_HITS="$(LC_ALL=C grep -a -o -- "$TYPE_U" "$SOF" 2>/dev/null | wc -l | tr -d ' ')"
      case "${SO_HITS:-}" in ''|*[!0-9]*) SO_HITS=0 ;; esac
      if [ "$SO_HITS" -gt 0 ]; then
        record PASS 配置 "预编译库含型号 ${TYPE_U}" "$(basename "$SOF") 内命中 ${SO_HITS} 处 ${TYPE_U} 符号（如 Decoder${TYPE_U}<...>）"
      else
        record FAIL 配置 "预编译库不含型号 ${TYPE_U}" \
          "$(basename "$SOF") 里搜不到 ${TYPE_U}：这是旧库（OW2 需要 2026-12-10 之后的提交），必须 git pull 取新 .so 再编译，否则点云解析不出来"
      fi
    fi

    # (3) 标定目录与文件
    CALDIR="$ROOT/src/inno_lidar_ros/config/${MDIR}"
    if [ -d "$CALDIR" ]; then
      CSVN="$(find "$CALDIR" -maxdepth 1 -type f -name '*.csv' 2>/dev/null | wc -l | tr -d ' ')"
      if [ "${CSVN:-0}" -gt 0 ]; then
        record PASS 配置 "${TYPE_U} 标定目录存在" "config/${MDIR}/（${CSVN} 个 csv）"
      else
        record FAIL 配置 "${TYPE_U} 标定目录里没有 csv" "config/${MDIR}/ 是空目录，驱动遍历后同样会崩"
      fi
      MISSREQ=""
      for f in $(printf '%s' "${MREQ:-}" | tr ',' ' '); do
        [ -f "$CALDIR/$f" ] || MISSREQ="${MISSREQ}${f} "
      done
      if [ -n "${MISSREQ:-}" ]; then
        record WARN 配置 "${TYPE_U} 标定目录缺常规文件" "${MISSREQ}（可能只是版本差异；若点云角度异常请核对标定）"
      elif [ -n "${MREQ:-}" ]; then
        record PASS 配置 "${TYPE_U} 标定文件齐全" "${MREQ}"
      fi
    else
      record FAIL 配置 "缺少 ${TYPE_U} 标定目录" "config/${MDIR}/ 不存在（仓库不完整，或该型号尚未随仓库发布）"
    fi
  else
    record FAIL 配置 "lidar_type=${LIDAR_TYPE} 不在支持列表" "支持: $(model_names)；其它值启动即 exit(-1)"
  fi

  case "${MSG_SRC:-}" in
    0) record FAIL 配置 "msg_source=0 不被驱动支持" \
         "node_manager.cpp 的 switch 只有 1(实时雷达)/2(pcap)，0 会打印 Unsupported LiDAR message source 后 exit(-1)；默认 yaml 里那句 #0: not use Lidar 注释是过期的" ;;
    1) record PASS 配置 "msg_source=1（实时雷达）" "雷达 IP ${IP_CFG:-未配置}，端口 ${PORT_CFG:-未配置}；如需验证连通加 --net" ;;
    2)
      if [ -n "${PCAP:-}" ] && [ ! -f "$PCAP" ]; then
        record FAIL 配置 "pcap_file 指向的文件不存在" "$PCAP"
      elif [ -n "${PCAP:-}" ] && [ ! -r "$PCAP" ]; then
        record FAIL 配置 "pcap_file 不可读" "$PCAP"
      elif [ -n "${PCAP:-}" ]; then
        record PASS 配置 "msg_source=2（pcap 回放）" "文件存在: $PCAP"
      else
        record FAIL 配置 "msg_source=2 但 pcap_file 为空" "驱动会报 ERROR_PCAPWRONGPATH"
      fi ;;
    *) record FAIL 配置 "msg_source=${MSG_SRC:-未配置} 不被驱动支持" "只能填 1（实时雷达）或 2（pcap 回放）" ;;
  esac

  if [ -z "${CALIB:-}" ] && [ "${DEV_CALIB:-false}" != "true" ]; then
    # 空值 = 直接 SearchFiles("")，fs::directory_iterator 打不开空路径 → 未捕获异常 → SIGABRT(-6)
    record FAIL 配置 "calibrate_folder 为空且 is_device_load_calibration=false" \
      "驱动会对空路径做 fs::directory_iterator，抛 filesystem_error 后 abort（exit -6）；请填绝对路径，或确认设备内置标定后把 is_device_load_calibration 改成 true"
  elif [ -n "${CALIB:-}" ]; then
    case "$CALIB" in
      /*) ABS_OK=1 ;;
      *)  ABS_OK=0 ;;
    esac
    if [ "$ABS_OK" = "0" ]; then
      # 少了开头的 / —— 驱动会当成相对路径（roslaunch 下 cwd 是 ~/.ros），必崩
      if [ -d "$ROOT/$CALIB" ]; then
        record FAIL 配置 "calibrate_folder 不是绝对路径（缺少开头的 /）" \
          "「$CALIB」会按相对路径解析；目录实际在 $ROOT/$CALIB，请改成该绝对路径"
      else
        record FAIL 配置 "calibrate_folder 不是绝对路径（缺少开头的 /）" "$CALIB"
      fi
    elif [ ! -d "$CALIB" ]; then
      record FAIL 配置 "calibrate_folder 路径不存在" "$CALIB（目录不存在，驱动遍历时抛 filesystem_error 并 abort）"
    elif [ -z "$(find "$CALIB" -maxdepth 1 -type f -name '*.csv' 2>/dev/null | head -n 1)" ]; then
      record FAIL 配置 "calibrate_folder 目录里没有 .csv" "$CALIB（标定文件没放进来，驱动同样会崩）"
    else
      record PASS 配置 "标定来源已配置" \
        "calibrate_folder=${CALIB}（$(find "$CALIB" -maxdepth 1 -type f -name '*.csv' 2>/dev/null | wc -l | tr -d ' ') 个 csv） device_load=${DEV_CALIB:-false}"
    fi
  else
    record INFO 配置 "标定来源" "走设备内置标定（is_device_load_calibration=true）"
  fi
fi
fi   # --ignore-config

# ==============================================================================
# 7. 真实编译验证（--build）
# ==============================================================================
if [ "$DO_BUILD" = "1" ]; then
  section "7. 真实编译验证（--build，副本构建，不改原仓库）"
  BTMP=""
  mk_tmp && BTMP="$TMPD"
  if [ -z "$BTMP" ]; then
    record FAIL 构建 "无法创建临时目录" "mktemp 失败"
  else
    if cp -a -- "$ROOT" "$BTMP/repo" 2>/dev/null && [ -d "$BTMP/repo/src" ]; then
      rm -rf -- "$BTMP/repo/.git"
      BS="build_ros1.sh"; [ "$BRANCH" = "ros2" ] && BS="build_ros2.sh"
      SERVER_SETUP="/opt/ros/${ROS_DISTRO_EFF}/setup.bash"
      (
        cd "$BTMP/repo" || exit 90
        set +u
        if [ -n "$ROS_DISTRO_EFF" ] && [ -f "$SERVER_SETUP" ]; then . "$SERVER_SETUP" >/dev/null 2>&1 || true; fi
        timeout --signal=TERM "$CHECK_TIMEOUT" bash "./$BS"
      ) > "$BTMP/build.log" 2>&1
      RC=$?
      if [ "$RC" -eq 0 ]; then
        case "$BRANCH" in
          ros1) BIN="$BTMP/repo/devel/lib/inno_lidar_ros/inno_lidar_node" ;;
          ros2) BIN="$BTMP/repo/install/inno_lidar_ros/lib/inno_lidar_ros/inno_lidar_node" ;;
        esac
        if [ -f "$BIN" ]; then
          record PASS 构建 "编译成功" "$(basename "$BIN") $(( $(stat -c '%s' "$BIN") / 1024 )) KB"
        else
          record WARN 构建 "构建返回 0 但未找到可执行文件" "预期 ${BIN}"
        fi
      elif [ "$RC" -eq 124 ]; then
        record FAIL 构建 "编译超时（${CHECK_TIMEOUT}s）" "可用 --timeout 调大；查看日志末尾"
      else
        record FAIL 构建 "编译失败（退出码 ${RC}）" "日志末尾见下；完整日志在本次临时目录（退出时已清理，需要保留请用 --log）"
      fi
      if [ "$RC" -ne 0 ] && [ "$QUIET" = "0" ]; then
        printf '%s' "$C_DIM"
        tail -n 25 "$BTMP/build.log" 2>/dev/null | sed 's/^/    | /'
        printf '%s\n' "$C_RST"
      fi
    else
      record FAIL 构建 "复制仓库到临时目录失败" "检查磁盘空间与权限"
    fi
  fi
fi

# ==============================================================================
# 8. 雷达连通性（--net）
# ==============================================================================
if [ "$DO_NET" = "1" ]; then
  section "8. 雷达连通性（--net）"
  IP="${LIDAR_IP:-$(cfg_get check_lidar_ip "$CFG" 2>/dev/null || true)}"
  PORT="${LIDAR_PORT:-$(cfg_get cloud_port "$CFG" 2>/dev/null || true)}"

  if [ -z "${IP:-}" ]; then
    record FAIL 网络 "没有雷达 IP" "config.yaml 无 check_lidar_ip，也未传 --lidar-ip"
  else
    if have ping; then
      if ping -c 2 -W 2 "$IP" >/dev/null 2>&1; then
        record PASS 网络 "雷达 ${IP} 可达" "ping 通"
      else
        record FAIL 网络 "雷达 ${IP} 不可达" "检查网线/网段/防火墙；config.yaml 的 check_lidar_ip 需与实际一致"
      fi
    else
      record SKIP 网络 "ping 不可用" "iputils-ping 未安装"
    fi

    # 同网段判断（按 /24 粗判，给出可操作提示）
    PREFIX="${IP%.*}"
    LOCAL_NET="$(ip -o -4 addr show scope global 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | tr '\n' ' ')"
    if [ -z "${LOCAL_NET// /}" ]; then
      record SKIP 网络 "无法读取本机 IPv4 地址" "iproute2 的 ip 命令不可用，无法判断网段"
    else
      case " ${LOCAL_NET} " in
        *" ${PREFIX}."*) record PASS 网络 "主机存在与雷达同网段的地址" "本机地址: ${LOCAL_NET}" ;;
        *) record FAIL 网络 "本机没有 ${PREFIX}.x 网段地址" "本机: ${LOCAL_NET}；雷达默认网段 192.168.1.x" ;;
      esac
    fi

    case "$PORT" in
      ""|*[!0-9]*) record WARN 网络 "cloud_port 未配置或非法" "${PORT:-空}" ;;
      *) record INFO 网络 "点云 UDP 端口" "${PORT}（雷达向本机该端口发数据；用 ss -lun 可确认监听）" ;;
    esac
  fi

  RMM="$(cat /proc/sys/net/core/rmem_max 2>/dev/null || echo 0)"
  if [ "${RMM:-0}" -lt 4194304 ] 2>/dev/null; then
    record WARN 网络 "UDP 接收缓冲偏小（rmem_max=${RMM}）" "高线束雷达易丢包，可 sysctl -w net.core.rmem_max=26214400（重启后需写 /etc/sysctl.conf）"
  else
    record PASS 网络 "UDP 接收缓冲充足" "net.core.rmem_max=${RMM}"
  fi
fi

# ==============================================================================
# 9. 板端专项（aarch64 / RK3588）
# ==============================================================================
if [ "$ARCH" = "aarch64" ]; then
  section "9. 板端专项（aarch64 / RK3588）"

  ROOT_SRC="$(findmnt -no SOURCE / 2>/dev/null || true)"
  ROOT_FS="$(findmnt -no FSTYPE / 2>/dev/null || true)"
  case "$ROOT_SRC" in
    *mmcblk*|*nvme*|*/dev/sd*) record INFO 板端 "根分区设备" "${ROOT_SRC} (${ROOT_FS:-?})" ;;
    *)                         record SKIP 板端 "根分区设备" "读不到（容器环境？）" ;;
  esac

  SWAP_MB="$(awk '/SwapTotal/ {print int($2/1024)}' "$PROCROOT/meminfo" 2>/dev/null || echo 0)"
  if [ "${SWAP_MB:-0}" -ge 2048 ] 2>/dev/null; then
    record PASS 板端 "swap 容量" "${SWAP_MB} MB"
  else
    record WARN 板端 "swap 偏小（${SWAP_MB:-0} MB）" "8GB 板卡上并行度过高跑 LTO 会被 OOM killer 打断；降到 4 线程，或开 zram（sudo apt install zram-tools）"
  fi

  TMAX=0
  for z in "$SYSROOT"/class/thermal/thermal_zone*/temp; do
    [ -r "$z" ] || continue
    t="$(cat "$z" 2>/dev/null || echo 0)"
    case "$t" in ''|*[!0-9]*) continue ;; esac
    [ "$t" -gt "$TMAX" ] 2>/dev/null && TMAX="$t"
  done
  if [ "$TMAX" -ge 70000 ] 2>/dev/null; then
    record WARN 板端 "SoC 温度偏高（$((TMAX/1000))°C）" "编译前先降温/加散热；过热降频会让 LTO 编译时间成倍增加"
  elif [ "$TMAX" -gt 0 ] 2>/dev/null; then
    record INFO 板端 "SoC 温度" "$((TMAX/1000))°C"
  else
    record SKIP 板端 "读不到 SoC 温度" "${SYSROOT}/class/thermal 不可用"
  fi

  RMM="$(cat "$PROCROOT/sys/net/core/rmem_max" 2>/dev/null || echo 0)"
  if [ "${RMM:-0}" -lt 8388608 ] 2>/dev/null; then
    record WARN 板端 "UDP 接收缓冲偏小（rmem_max=${RMM:-0}）" "192 线全速灌包会丢点；sudo sysctl -w net.core.rmem_max=26214400，并写进 /etc/sysctl.d/99-lidar.conf"
  else
    record PASS 板端 "UDP 接收缓冲" "net.core.rmem_max=${RMM}"
  fi

  if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
    record INFO 板端 "无图形显示" "ros2_start.launch.py 会连带启动 rviz2（板端通常起不来），可删掉该节点或用 xvfb-run"
  else
    record INFO 板端 "图形显示" "DISPLAY=${DISPLAY:-} WAYLAND_DISPLAY=${WAYLAND_DISPLAY:-}"
  fi

  record INFO 板端 "编译并行度建议" "8GB 内存 + LTO：建议 --jobs 4；64G eMMC 上首次完整编译约 8~15 分钟"
fi

# ==============================================================================
# 汇总
# ==============================================================================
[ "$QUIET" = "0" ] && printf '\n%s── 汇总 ──%s\n' "$C_BLU" "$C_RST"
printf '  通过 %d / 警告 %d / 失败 %d / 跳过 %d    %s\n' \
  "$PASS_CNT" "$WARN_CNT" "$FAIL_CNT" "$SKIP_CNT" \
  "$([ "$FAIL_CNT" -gt 0 ] && echo '存在阻塞项' || echo '无明显阻塞项')"

if [ "$FAIL_CNT" -gt 0 ]; then
  printf '\n  失败项:\n'
  for it in "${FAILED_ITEMS[@]}"; do printf '   - %s\n' "$it"; done
fi

if [ ${#FIXES[@]} -gt 0 ]; then
  printf '\n  缺失的 apt 包（一条命令装齐）:\n'
  printf '   sudo apt-get update && sudo apt-get install -y %s\n' "${FIXES[*]}"
  printf '   %s注意: ros-* 包需要已添加 ROS 官方 apt 源（packages.ros.org），否则该行会报“无法定位软件包”。%s\n' "$C_DIM" "$C_RST"
fi

if [ "$DO_FIX" = "1" ] && [ ${#FIXES[@]} -gt 0 ]; then
  printf '\n  --fix 将执行: sudo apt-get install -y %s\n' "${FIXES[*]}"
  GO=0
  if [ "$ASSUME_YES" = "1" ]; then
    GO=1
  else
    printf '  输入 yes 继续，其他任意输入跳过: '
    read -r ans || ans=""
    [ "${ans:-}" = "yes" ] && GO=1
  fi
  if [ "$GO" = "1" ]; then
    if sudo apt-get update && sudo apt-get install -y "${FIXES[@]}"; then
      printf '  apt 安装流程结束，请重新运行本脚本确认（ROS 包安装后需重新 source 环境）。\n'
    else
      printf '  apt 安装失败，请检查网络 / apt 源配置。\n'
    fi
  else
    printf '  已跳过安装。\n'
  fi
fi

# ------------------------------ JSON 报告 -------------------------------------
json_escape() {
  local s="$1"
  s="${s//\\/\\\\}"
  s="${s//\"/\\\"}"
  s="${s//$'\t'/\\t}"
  s="${s//$'\n'/\\n}"
  s="${s//$'\r'/}"
  printf '%s' "$s"
}

if [ -n "$JSON_OUT" ]; then
  mkdir -p -- "$(dirname -- "$JSON_OUT")" 2>/dev/null || true
  {
    printf '{\n'
    printf '  "script": "check_env.sh",\n'
    printf '  "timestamp": "%s",\n' "$(json_escape "$(date -Iseconds 2>/dev/null || date)")"
    printf '  "host": {"os": "%s", "version": "%s", "kernel": "%s", "arch": "%s", "repo": "%s"},\n' \
      "$(json_escape "$OS_ID")" "$(json_escape "$OS_VER")" "$(json_escape "$KREL")" \
      "$(json_escape "$ARCH")" "$(json_escape "$ROOT")"
    printf '  "target": {"branch": "%s", "expected_ros_distro": "%s", "ros_distro": "%s"},\n' \
      "$(json_escape "$BRANCH")" "$(json_escape "$EXPECTED")" "$(json_escape "${ROS_DISTRO_EFF:-}")"
    printf '  "summary": {"pass": %d, "warn": %d, "fail": %d, "skip": %d, "ok": %s},\n' \
      "$PASS_CNT" "$WARN_CNT" "$FAIL_CNT" "$SKIP_CNT" \
      "$([ "$FAIL_CNT" -gt 0 ] && echo false || echo true)"
    printf '  "missing_apt_packages": ['
    first=1
    for p in ${FIXES[@]+"${FIXES[@]}"}; do
      [ "$first" = "1" ] || printf ', '
      printf '"%s"' "$(json_escape "$p")"
      first=0
    done
    printf '],\n'
    printf '  "checks": [\n'
    idx=0
    for line in ${RES[@]+"${RES[@]}"}; do
      idx=$((idx+1))
      IFS=$'\x1f' read -r st gp it dt <<< "$line"
      printf '    {"status": "%s", "group": "%s", "item": "%s", "detail": "%s"}' \
        "$(json_escape "$st")" "$(json_escape "$gp")" "$(json_escape "$it")" "$(json_escape "${dt:-}")"
      [ "$idx" -ge "${#RES[@]}" ] || printf ','
      printf '\n'
    done
    printf '  ]\n'
    printf '}\n'
  } > "$JSON_OUT"
  printf '\n  JSON 报告已写入: %s\n' "$JSON_OUT"
fi

[ "$FAIL_CNT" -gt 0 ] && exit 1
[ "$STRICT" = "1" ] && [ "$WARN_CNT" -gt 0 ] && exit 1
exit 0