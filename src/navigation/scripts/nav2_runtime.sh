# Optional workspace-local Humble runtime for machines without Nav2 servers.
_nav2_prefix="${COLCON_CURRENT_PREFIX:-$AMENT_CURRENT_PREFIX}/../../build/nav2_runtime/opt/ros/humble"
if [ -x "$_nav2_prefix/lib/nav2_planner/planner_server" ] &&
   [ ! -x /opt/ros/humble/lib/nav2_planner/planner_server ]; then
  export FASTLIO_NAV2_RVIZ_LIBRARY="$_nav2_prefix/lib/libnav2_rviz_plugins.so"
  case ":${AMENT_PREFIX_PATH:-}:" in
    *:"$_nav2_prefix":*) ;;
    *)
      export AMENT_PREFIX_PATH="$_nav2_prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
      export LD_LIBRARY_PATH="$_nav2_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
      ;;
  esac
fi
unset _nav2_prefix
