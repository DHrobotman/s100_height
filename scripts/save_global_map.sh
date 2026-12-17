#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/runtime_env.sh"
export PYTHONNOUSERSITE=1
exec python3 - <<'PY'
import rclpy
from std_srvs.srv import Trigger
rclpy.init()
n=rclpy.create_node('save_global_map')
client=n.create_client(Trigger,'/global_mapping/save')
if not client.wait_for_service(timeout_sec=6.):
    raise SystemExit('No global mapper in this ROS domain')
future=client.call_async(Trigger.Request())
rclpy.spin_until_future_complete(n,future)
res=future.result()
print(res.message)
n.destroy_node()
rclpy.shutdown()
raise SystemExit(0 if res.success else 1)
PY
