#!/usr/bin/env bash

set -Eeuo pipefail

WS="/root/ros2_ws/ur5e_grasp_ws"
RAW="${WS}/third_party/electrical_cad/raw"

mkdir -p \
"${RAW}/mcb_2p" \
"${RAW}/contactor_lc1d" \
"${RAW}/terminal_ut25" \
"${RAW}/din_rail"

PASS=0
FAIL=0

download_zip()
{
    local label="$1"
    local url="$2"
    local output="$3"
    local temp="${output}.part"

    echo
    echo "===== 下载 ${label} ====="
    echo "来源：${url}"

    rm -f "${temp}" "${output}"

    curl \
        -L \
        --retry 3 \
        --retry-delay 2 \
        --connect-timeout 20 \
        --max-time 600 \
        -A "Mozilla/5.0" \
        -o "${temp}" \
        "${url}" \
        || true

    if [ ! -s "${temp}" ]; then
        echo "[失败] 没有下载到数据：${label}"
        rm -f "${temp}"
        return 1
    fi

    if unzip -tq "${temp}" >/dev/null 2>&1; then
        mv "${temp}" "${output}"

        echo "[通过] ${label}"
        echo "文件：${output}"
        du -h "${output}"
        return 0
    fi

    echo "[失败] 下载结果不是有效ZIP：${label}"
    echo "文件类型：$(file -b "${temp}" 2>/dev/null || true)"

    echo "前120字节："
    head -c 120 "${temp}" 2>/dev/null || true
    echo

    rm -f "${temp}"
    return 1
}

download_step()
{
    local label="$1"
    local url="$2"
    local output="$3"
    local temp="${output}.part"

    echo
    echo "===== 下载 ${label} ====="
    echo "来源：${url}"

    rm -f "${temp}" "${output}"

    curl \
        -L \
        --retry 3 \
        --retry-delay 2 \
        --connect-timeout 20 \
        --max-time 600 \
        -A "Mozilla/5.0" \
        -o "${temp}" \
        "${url}" \
        || true

    if [ ! -s "${temp}" ]; then
        echo "[失败] 没有下载到数据：${label}"
        rm -f "${temp}"
        return 1
    fi

    if grep -a -q "ISO-10303-21" "${temp}"; then
        mv "${temp}" "${output}"

        echo "[通过] ${label}"
        echo "文件：${output}"
        du -h "${output}"
        return 0
    fi

    echo "[失败] 下载结果不是有效STEP：${label}"
    echo "文件类型：$(file -b "${temp}" 2>/dev/null || true)"

    rm -f "${temp}"
    return 1
}

# ============================================================
# 1. Schneider Acti9 iC60 2P断路器
# 官方下载文档编号：MCADFD0000988_3D-CAD
# ============================================================

if download_zip \
    "Acti9 iC60 2P断路器CAD" \
    "https://download.se.com/files?p_Doc_Ref=MCADFD0000988_3D-CAD" \
    "${RAW}/mcb_2p/Acti9_iC60_2P_CAD.zip"
then
    PASS=$((PASS + 1))
else
    FAIL=$((FAIL + 1))
fi

# ============================================================
# 2. Schneider TeSys LC1D09BL接触器
# 先下载型号专用CAD，失败后尝试新版3D CAD
# ============================================================

if download_zip \
    "TeSys LC1D09BL接触器CAD" \
    "https://download.se.com/files?p_Doc_Ref=LC1D09BL_CAD" \
    "${RAW}/contactor_lc1d/LC1D09BL_CAD.zip"
then
    PASS=$((PASS + 1))
else
    echo "[提示] 尝试接触器新版CAD资源"

    if download_zip \
        "TeSys LC1D09新版接触器CAD" \
        "https://download.se.com/files?p_Doc_Ref=MCADPP0003371_3D-CAD" \
        "${RAW}/contactor_lc1d/LC1D09_NEW_CAD.zip"
    then
        PASS=$((PASS + 1))
    else
        FAIL=$((FAIL + 1))
    fi
fi

# ============================================================
# 3. Phoenix Contact UT 2.5单个端子块
# ============================================================

if download_step \
    "Phoenix Contact UT 2.5端子块" \
    "https://stex24.com/stp/101304.stp" \
    "${RAW}/terminal_ut25/Phoenix_UT_2_5_3044076.stp"
then
    PASS=$((PASS + 1))
else
    FAIL=$((FAIL + 1))
fi

# ============================================================
# 4. 金属DIN导轨STEP压缩包
# ============================================================

if download_zip \
    "35毫米金属DIN导轨" \
    "https://wiki.teltonika-networks.com/images/d/df/Networking_accessories_spatial_measurements_metal_din_rail_step_3d_view.zip" \
    "${RAW}/din_rail/Metal_DIN_Rail_STEP.zip"
then
    PASS=$((PASS + 1))
else
    FAIL=$((FAIL + 1))
fi

echo
echo "=========================================="
echo "CAD下载结果：通过 ${PASS}/4，失败 ${FAIL}/4"
echo "=========================================="

find "${RAW}" \
    -type f \
    -printf "%p  %k KB\n" \
    | sort

if [ "${FAIL}" -ne 0 ]; then
    echo
    echo "[提示] 有资源需要通过后面的本地下载网页获取"
    exit 2
fi

echo
echo "[通过] 四类CAD资源全部下载完成"
