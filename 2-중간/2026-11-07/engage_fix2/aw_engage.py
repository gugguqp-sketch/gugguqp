#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""컨테이너 안: 초기 위치 -> 목적지 -> 자율주행 시작 을 Autoware AD API 로 차례로 보냄
(RViz 에서 2D Pose Estimate -> 2D Goal Pose -> Operation Mode 의 AUTO 를 누르는 것과 같음)

    python3 /root/yongam_team_autoware/container/aw_engage.py                         main -> parallel (v20 A 경로 + 갓길 평행주차)
    python3 /root/yongam_team_autoware/container/aw_engage.py --goal parking          주차하지 않고 주차 자리 옆 차로에서 정지
    python3 /root/yongam_team_autoware/container/aw_engage.py --goal west             가운데 교차로 좌회전까지만
    python3 /root/yongam_team_autoware/container/aw_engage.py --start intro --goal parking
    python3 /root/yongam_team_autoware/container/aw_engage.py --no-engage             위치·목적지만 넣고 출발은 RViz AUTO 로
    python3 /root/yongam_team_autoware/container/aw_engage.py --list                  출발점·목적지 이름 보기

출발점은 호스트 aw_host.py 가 차를 놓은 곳과 같아야 합니다 (둘 다 map/routes.json 의 같은 이름).
초기 위치는 base_link(뒤 차축 가운데) 기준이라 routes.json 의 base_link 값을 씁니다.
"""
import argparse
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_MAP = os.path.join(os.path.dirname(HERE), "map")

LOC_INITIALIZED = 3
ROUTE_SET = 2
MODE_AUTONOMOUS = 2


def log(msg):
    print("[engage] " + msg)
    sys.stdout.flush()


def main():
    ap = argparse.ArgumentParser(description="Autoware: 초기 위치 -> 목적지 -> 자율주행 시작")
    ap.add_argument("--map", default=DEFAULT_MAP)
    ap.add_argument("--start", default="main", help="출발점 이름 (routes.json)")
    ap.add_argument("--goal", default="parking", help="목적지 이름 (routes.json): west, t910, parking(기본), parallel(갓길 지도일 때만)")
    ap.add_argument("--goal-xy", nargs=3, type=float, metavar=("X", "Y", "YAW_DEG"),
                    help="목적지를 map 좌표로 직접 (RViz 에서 본 값)")
    ap.add_argument("--no-engage", action="store_true", help="위치·목적지만 넣고 자율주행 시작은 하지 않음")
    ap.add_argument("--list", action="store_true", help="출발점·목적지 목록만 보기")
    args = ap.parse_args()

    with open(os.path.join(args.map, "routes.json"), encoding="utf-8") as f:
        routes = json.load(f)
    if args.list:
        for grp in ("start", "goal"):
            for n, p in routes[grp].items():
                print("%-5s %-8s 도로 %d 차로 %+d s %.0f  map (%.1f, %.1f)  %s" % (
                    grp, n, p["road"], p["lane"], p["s"], p["center"][0], p["center"][1], p["note"]))
        return 0
    if args.start not in routes["start"]:
        log("출발점 이름은 %s 중 하나" % ", ".join(routes["start"]))
        return 1
    sp = routes["start"][args.start]["base_link"]
    start = (sp[0], sp[1], sp[2], math.radians(sp[3]))
    if args.goal_xy:
        goal = (args.goal_xy[0], args.goal_xy[1], 0.0, math.radians(args.goal_xy[2]))
        goal_name = "직접 지정"
    else:
        if args.goal not in routes["goal"]:
            log("목적지 이름은 %s 중 하나" % ", ".join(routes["goal"]))
            return 1
        gp = routes["goal"][args.goal]["base_link"]
        goal = (gp[0], gp[1], gp[2], math.radians(gp[3]))
        goal_name = "%s (%s)" % (args.goal, routes["goal"][args.goal]["note"])
    log("초기 위치 %s: map x=%.2f y=%.2f yaw=%.0f도" % (args.start, start[0], start[1], math.degrees(start[3])))
    log("목적지 %s: map x=%.2f y=%.2f yaw=%.0f도" % (goal_name, goal[0], goal[1], math.degrees(goal[3])))

    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import Pose, PoseWithCovarianceStamped
    from autoware_adapi_v1_msgs.msg import LocalizationInitializationState, OperationModeState, RouteState
    from autoware_adapi_v1_msgs.srv import ChangeOperationMode, ClearRoute, InitializeLocalization, SetRoutePoints

    rclpy.init()
    node = Node("yongam_engage", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    st = {"loc": None, "route": None, "op": None}
    node.create_subscription(LocalizationInitializationState, "/api/localization/initialization_state",
                             lambda m: st.__setitem__("loc", m), qos)
    node.create_subscription(RouteState, "/api/routing/state", lambda m: st.__setitem__("route", m), qos)
    node.create_subscription(OperationModeState, "/api/operation_mode/state", lambda m: st.__setitem__("op", m), qos)
    clients = {}

    def spin(sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def wait_for(pred, timeout, what):
        end, last = time.time() + timeout, time.time()
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
            if pred():
                return True
            if time.time() - last > 5.0:
                last = time.time()
                log("  ... %s 기다리는 중" % what)
        return False

    def call(srv_type, name, req, timeout=60.0):
        if name not in clients:
            clients[name] = node.create_client(srv_type, name)
        cli = clients[name]
        end = time.time() + timeout
        while not cli.wait_for_service(timeout_sec=1.0):
            if time.time() > end:
                raise RuntimeError("서비스가 없습니다: %s (Autoware 가 다 떴나요?)" % name)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
        if not fut.done() or fut.result() is None:
            raise RuntimeError("응답이 없습니다: %s" % name)
        s = fut.result().status
        return bool(s.success), s.code, s.message

    def pose(p):
        msg = Pose()
        msg.position.x, msg.position.y, msg.position.z = float(p[0]), float(p[1]), float(p[2])
        msg.orientation.z, msg.orientation.w = math.sin(p[3] / 2.0), math.cos(p[3] / 2.0)
        return msg

    try:
        spin(1.0)
        op = st["op"]
        if op is not None and op.mode == MODE_AUTONOMOUS:
            log("자율주행 중이라 먼저 STOP 모드로 바꿈")
            call(ChangeOperationMode, "/api/operation_mode/change_to_stop", ChangeOperationMode.Request())
            wait_for(lambda: st["op"] is not None and st["op"].mode != MODE_AUTONOMOUS, 15.0, "STOP 모드")

        # 1) 초기 위치 -> NDT 가 점군 지도에 맞춤
        req = InitializeLocalization.Request()
        p = PoseWithCovarianceStamped()
        p.header.frame_id = "map"
        p.header.stamp = node.get_clock().now().to_msg()
        p.pose.pose = pose(start)
        cov = [0.0] * 36
        cov[0], cov[7], cov[35] = 0.25, 0.25, 0.06853891909122467
        p.pose.covariance = cov
        req.pose = [p]
        for attempt in range(1, 4):
            ok, code, msg = call(InitializeLocalization, "/api/localization/initialize", req)
            log("초기 위치 보냄 (%d번째): %s %s" % (attempt, "성공" if ok else "실패", msg))
            if ok and wait_for(lambda: st["loc"] is not None and st["loc"].state == LOC_INITIALIZED, 30.0,
                               "위치 추정 초기화"):
                break
            spin(2.0)
        else:
            raise RuntimeError("위치 추정 초기화가 안 됩니다. 호스트 aw_host.py 가 차를 같은 출발점(--start %s)에 놓았는지, "
                               "pointcloud_map.pcd 가 CARLA 맵과 맞는지(record_pcd.py) 확인하세요." % args.start)
        log("위치 추정 OK")

        # 2) 목적지 (이전 경로가 남아 있으면 먼저 지우고, 정말 지워질 때까지 기다림)
        for attempt in range(1, 4):
            if st["route"] is None or st["route"].state != ROUTE_SET:
                break
            try:
                ok, code, msg = call(ClearRoute, "/api/routing/clear_route", ClearRoute.Request(), timeout=10.0)
                log("이전 경로 지움 (%d번째): %s %s" % (attempt, "성공" if ok else "실패", msg))
            except RuntimeError as e:
                log("이전 경로 지우기 실패: %s" % e)
            wait_for(lambda: st["route"] is not None and st["route"].state != ROUTE_SET, 5.0, "이전 경로 지우기")
        else:
            raise RuntimeError("이전 경로가 지워지지 않습니다. RViz 의 Routing 'Clear' 를 누르거나 Autoware 를 다시 켜세요.")
        rq = SetRoutePoints.Request()
        rq.header.frame_id = "map"
        rq.header.stamp = node.get_clock().now().to_msg()
        if hasattr(rq, "option") and hasattr(rq.option, "allow_goal_modification"):
            # 갓길(평행주차) 목적지는 Autoware 갓길 정차(goal_planner)가 주차 차 사이 빈 곳으로 조금 옮길 수 있게 허용
            rq.option.allow_goal_modification = (not args.goal_xy) and args.goal == "parallel"
        rq.goal = pose(goal)
        rq.waypoints = []
        for attempt in range(1, 4):
            ok, code, msg = call(SetRoutePoints, "/api/routing/set_route_points", rq)
            if ok or "already" not in msg:
                break
            # 경로 상태를 아직 못 받았거나 지우기가 늦은 경우: 지우고 다시
            ok2, _, msg2 = call(ClearRoute, "/api/routing/clear_route", ClearRoute.Request(), timeout=10.0)
            log("남아 있던 경로를 지우고 다시 넣음 (%d번째): 지우기 %s %s" % (attempt, "성공" if ok2 else "실패", msg2))
            spin(2.0)
            rq.header.stamp = node.get_clock().now().to_msg()
        if not ok:
            raise RuntimeError("경로를 만들지 못했습니다: %s (%s)" % (msg, code))
        if not wait_for(lambda: st["route"] is not None and st["route"].state == ROUTE_SET, 20.0, "경로"):
            raise RuntimeError("경로 상태가 SET 이 되지 않습니다")
        log("경로 OK")
        if args.no_engage:
            log("--no-engage: 출발은 RViz 의 Operation Mode 패널 AUTO 로 하세요")
            return 0

        # 3) 자율주행 시작
        if not wait_for(lambda: st["op"] is not None and st["op"].is_autonomous_mode_available, 60.0,
                        "자율주행 가능 상태"):
            raise RuntimeError("자율주행으로 바꿀 수 없는 상태입니다 (RViz 의 Diagnostics / 경로·궤적을 확인)")
        if not st["op"].is_autoware_control_enabled:
            call(ChangeOperationMode, "/api/operation_mode/enable_autoware_control", ChangeOperationMode.Request())
        for attempt in range(1, 6):
            ok, code, msg = call(ChangeOperationMode, "/api/operation_mode/change_to_autonomous",
                                 ChangeOperationMode.Request())
            if ok and wait_for(lambda: st["op"] is not None and st["op"].mode == MODE_AUTONOMOUS, 10.0, "AUTO 모드"):
                log("자율주행 시작! (Autoware 가 A 를 운전합니다)")
                return 0
            log("자율주행 시작 실패 (%d번째): %s" % (attempt, msg))
            spin(2.0)
        raise RuntimeError("자율주행으로 바꾸지 못했습니다")
    except (RuntimeError, TimeoutError) as e:
        log("멈춤: %s" % e)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
