# 在当前 Bash 中加载工作区。用 source ./ros2_env.bash 调用。
if [[ $BASH_SOURCE == "$0" ]]; then
    printf '%s\n' '请在 Bash 中运行 source ./ros2_env.bash' >&2
    exit 1
fi

_grasp_hexapod_load_ros2() {
    local -
    set +u
    local root distro prefix module paths
    local -a candidates=()
    root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)" || return 1
    paths=":${CMAKE_PREFIX_PATH-}:${AMENT_PREFIX_PATH-}:${PYTHONPATH-}:${PATH-}:"
    if [[ -n ${ROS_VERSION-} && $ROS_VERSION != 2 || -n ${ROS_ROOT-} ||
          -n ${ROS_PACKAGE_PATH-} || -n ${ROS_MASTER_URI-} || $paths == *:/opt/ros/noetic/* ]]; then
        printf '%s\n' '检测到旧 ROS 环境。请另开未加载 ROS 的 Bash 终端。' >&2
        return 1
    fi
    distro=${ROS_DISTRO-}
    if [[ -z $distro ]]; then
        for prefix in /opt/ros/*/setup.bash; do
            if [[ -f $prefix ]]; then candidates+=("${prefix%/setup.bash}"); fi
        done
        if (( ${#candidates[@]} != 1 )); then
            printf '%s\n' '无法唯一确定 ROS 版本。请先在新终端加载 Humble 或 Jazzy 的 setup.bash。' >&2
            return 1
        fi
        distro=${candidates[0]##*/}
    fi
    if [[ $distro != humble && $distro != jazzy || ! -f /opt/ros/$distro/setup.bash ]]; then
        printf '%s\n' '需要安装在 /opt/ros 下的 ROS 2 Humble 或 Jazzy。' >&2
        return 1
    fi
    for prefix in humble jazzy; do
        [[ $prefix != "$distro" ]] || continue
        if [[ $paths == *:/opt/ros/$prefix:* || $paths == *:/opt/ros/$prefix/* ]] ||
            { [[ -f "$root/install/setup.bash" ]] && grep -Fq "/opt/ros/$prefix" "$root/install/setup.bash"; }; then
            printf '%s\n' '发现其他 ROS 2 发行版。请使用独立终端和对应版本的构建目录。' >&2
            return 1
        fi
    done
    source "/opt/ros/$distro/setup.bash" || return 1
    if [[ -f $root/install/local_setup.bash ]]; then
        source "$root/install/local_setup.bash" || return 1
    fi
    module="$root/.venv/ros2"
    if [[ -d $module && :${PYTHONPATH-}: != *:"$module":* ]]; then
        export PYTHONPATH="$module${PYTHONPATH:+:$PYTHONPATH}"
    fi
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-92}"
    unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
    if [[ $distro == humble ]]; then
        unset ROS_AUTOMATIC_DISCOVERY_RANGE
        export ROS_LOCALHOST_ONLY=1

        # 可选 MCAP 仅补充系统搜索路径，不执行私有前缀中的环境脚本。
        local mcap="$root/.venv/mcap/opt/ros/humble" file dir
        for file in "$mcap"/lib/{libmcap,librosbag2_storage_mcap}.so \
                    "$mcap"/share/ament_index/resource_index/packages/{mcap_vendor,rosbag2_storage_mcap}; do
            [[ -f "$file" && -r "$file" && -O "$file" && ! -L "$file" ]] || return 0
            [[ "$file" != *.so || -s "$file" ]] || return 0
            dir=${file%/*}
            while [[ "$dir" != "$root" ]]; do
                [[ -d "$dir" && -O "$dir" && ! -L "$dir" ]] || return 0
                dir=${dir%/*}
            done
        done
        if [[ :${AMENT_PREFIX_PATH-}: != *:"$mcap":* ]]; then
            export AMENT_PREFIX_PATH="${AMENT_PREFIX_PATH:+$AMENT_PREFIX_PATH:}$mcap"
        fi
        if [[ :${LD_LIBRARY_PATH-}: != *:"$mcap/lib":* ]]; then
            export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$mcap/lib"
        fi
    else
        unset ROS_LOCALHOST_ONLY
        export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    fi
}

if _grasp_hexapod_load_ros2; then
    unset -f _grasp_hexapod_load_ros2
    return 0
else
    unset -f _grasp_hexapod_load_ros2
    return 1
fi
