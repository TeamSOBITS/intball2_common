#!/usr/bin/env python3
import argparse
import math
import os
import sys
import textwrap
import uuid

from ament_index_python.packages import get_package_share_directory
import rclpy
import yaml
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from visualization_msgs.msg import Marker

from intball2_programs.spawn.sim_models import (
    SIM_MODELS, ASTROBEE_COLLISION_BLOCK, ASTROBEE_VISUAL_PARTS,
    build_sim_model_xml, local_mesh_uri, astrobee_mesh_uri,
)
from intball2_programs.spawn.iss_follower import IssFollower, WORLD_FRAME
from intball2_programs.spawn.motion import DRIFT_MODES, DRIFT_WORLD, create_motion
from intball2_programs.spawn.quaternion import quaternion_multiply, rpy_deg_to_quaternion
from intball2_programs.ros import (
    DeleteModelServiceClient,
    MarkerArrayPublisher,
    SpawnModelServiceClient,
    TFClient,
)


DEFAULT_MODEL = 'box'
DEFAULT_SIZE = (0.45, 0.25, 1.7)
DEFAULT_OFFSET = (0.0, 0.0, 0.0)
DEFAULT_RPY = (0.0, 0.0, 0.0)
DEFAULT_FRAME = 'iss_body'
ISS_TF_FRAME = 'iss_body'

# boxのRViz Marker色。models/box.sdfの<material>(Gazebo上の色)と揃えること。
BOX_MODEL_NAME = 'box'
BOX_MARKER_COLOR = (1.0, 0.45, 0.0, 1.0)

# astrobee_freeflyer は複数visual/複数collisionの特殊構成のため、SIM_MODELS辞書ではなく
# 専用テンプレート(models/astrobee_freeflyer.sdf)を使う(sim_models.py参照)。
ASTROBEE_MODEL_NAME = 'astrobee_freeflyer'

# laptop は Gazebo には models/laptop.sdf(Gazebo Fuel の Travel_Mate_P_series_Notebook を include)
# で置く。RViz の Marker 用に同じモデルのメッシュを media/meshes/portable_objects に置いてあり、
# build_mesh_markers でそれを描く(sdf では include の姿勢が 0 なので、回転の補正は要らない)。
LAPTOP_MODEL_NAME = 'laptop'
LAPTOP_MESH_META = {
    'category': 'portable_objects',
    'folder': 'Travel_Mate_P_series_Notebook',
    'mesh': 'meshes/model.obj',
}


class SpawnBoxClient(Node):
    def __init__(self):
        super().__init__('spawn_box_client')
        self.spawn_service = SpawnModelServiceClient(self)
        self.delete_service = DeleteModelServiceClient(self)
        self.iss_follower = IssFollower(self)
        self.marker_pub = MarkerArrayPublisher(self, topic='spawned_model_markers')

    def wait_service(self, timeout_sec=10.0):
        return self.spawn_service.wait_for_service(timeout_sec)

    def spawn(self, name, model_xml, pose, reference_frame):
        return self.spawn_service.call(name, model_xml, pose, reference_frame)

    def delete_model(self, name):
        return self.delete_service.call(name)

    def build_pose(self, relative_pos, rpy):
        return self.iss_follower.to_world_pose(relative_pos, rpy_deg_to_quaternion(*rpy))

    def resolve_offset(self, target_frame, manual_offset, timeout_sec=5.0):
        """iss_bodyから見たtarget_frame原点 + manual_offset を返す。取得できなければNone。

        -fのフレーム(iss_bodyやspawn_locations.yamlの位置)はISSに固定されており、
        iss_bodyから見た位置は変わらないため、起動時に1回だけTFから取得する。
        /tfは約565Hzで届き、購読し続けるだけでCPUを大きく使うため、取得後は購読をやめる
        (docs/light_spawn_load_measurement.md参照)。
        """
        if not target_frame or target_frame == ISS_TF_FRAME:
            return list(manual_offset)
        tf_client = TFClient(self)
        deadline = self.get_clock().now() + Duration(seconds=timeout_sec)
        translation = None
        while rclpy.ok() and self.get_clock().now() < deadline:
            translation = tf_client.lookup_translation(ISS_TF_FRAME, target_frame)
            if translation is not None:
                break
            rclpy.spin_once(self, timeout_sec=0.1)
        tf_client.destroy()
        if translation is None:
            self.get_logger().error(
                f'TF lookup failed for {target_frame} -> {ISS_TF_FRAME} within {timeout_sec}s.'
            )
            return None
        return [translation[i] + manual_offset[i] for i in range(3)]


def build_collision_block(size_x, size_y, size_z):
    return (
        '      <collision name="collision">\n'
        '        <geometry>\n'
        f'          <box><size>{size_x} {size_y} {size_z}</size></box>\n'
        '        </geometry>\n'
        '      </collision>\n'
    )


def _new_marker(ns, marker_id, frame_id, stamp, marker_type):
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = stamp
    marker.ns = ns
    marker.id = marker_id
    marker.type = marker_type
    marker.action = Marker.ADD
    return marker


def _local_rotation_quaternion(pose_orientation, rpy_rad):
    roll, pitch, yaw = rpy_rad
    local = rpy_deg_to_quaternion(math.degrees(roll), math.degrees(pitch), math.degrees(yaw))
    return quaternion_multiply(pose_orientation, local)


def build_mesh_markers(ns, meta, pose, frame_id, stamp):
    """SIM_MODELS(tape/ctb_*/float_*)とlaptopの1メッシュ分のMarkerを返す。"""
    marker = _new_marker(ns, 0, frame_id, stamp, Marker.MESH_RESOURCE)
    marker.mesh_resource = local_mesh_uri(meta)
    marker.mesh_use_embedded_materials = True
    scale = float(meta.get('scale', 1))
    marker.scale.x = marker.scale.y = marker.scale.z = scale
    marker.pose.position = pose.position
    marker.pose.orientation = _local_rotation_quaternion(
        pose.orientation, meta.get('pose_rpy', (0.0, 0.0, 0.0))
    )
    marker.color.a = 1.0
    return [marker]


def build_astrobee_markers(ns, pose, frame_id, stamp):
    """astrobee_freeflyer(複数visual構成)のMarker一覧を返す。"""
    markers = []
    for idx, part in enumerate(ASTROBEE_VISUAL_PARTS):
        marker = _new_marker(ns, idx, frame_id, stamp, Marker.MESH_RESOURCE)
        marker.mesh_resource = astrobee_mesh_uri(part)
        marker.mesh_use_embedded_materials = True
        marker.scale.x = marker.scale.y = marker.scale.z = 1.0
        marker.pose.position = pose.position
        marker.pose.orientation = _local_rotation_quaternion(pose.orientation, part['rpy'])
        marker.color.a = 1.0
        markers.append(marker)
    return markers


def build_box_markers(ns, size, pose, frame_id, stamp, color=(0.2, 0.6, 1.0, 0.6)):
    """メッシュを持たないモデル(box/human)向けの簡易CUBE表示。"""
    marker = _new_marker(ns, 0, frame_id, stamp, Marker.CUBE)
    marker.scale.x, marker.scale.y, marker.scale.z = size
    marker.pose = pose
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
    return [marker]


def build_delete_markers(ns, count, frame_id):
    markers = []
    for idx in range(count):
        marker = Marker()
        marker.header.frame_id = frame_id
        marker.ns = ns
        marker.id = idx
        marker.action = Marker.DELETE
        markers.append(marker)
    return markers


def load_model_template(model_name):
    share_dir = get_package_share_directory('intball2_programs')
    model_path = os.path.join(share_dir, 'models', f'{model_name}.sdf')
    if not os.path.isfile(model_path):
        raise FileNotFoundError(f'Model SDF not found: {model_path}')
    with open(model_path, 'r', encoding='utf-8') as handle:
        return handle.read()


def build_model_xml(template, model_name, size, collision_enabled, fixed_collision_block=None):
    size_x, size_y, size_z = size
    if fixed_collision_block is not None:
        collision_block = fixed_collision_block if collision_enabled else ''
    else:
        collision_block = build_collision_block(size_x, size_y, size_z) if collision_enabled else ''
    return template.format(
        model_name=model_name,
        size_x=size_x,
        size_y=size_y,
        size_z=size_z,
        collision_block=collision_block,
    )


def _sdf_model_names():
    share_dir = get_package_share_directory('intball2_programs')
    models_dir = os.path.join(share_dir, 'models')
    if not os.path.isdir(models_dir):
        return []
    return [os.path.splitext(f)[0] for f in os.listdir(models_dir) if f.endswith('.sdf')]


def available_model_names():
    """-hのhelp文字列用。SIM_MODELS/models/*.sdfを都度読み直すため、
    どれかに項目が増減すれば次回の-h実行時から自動で反映される。
    照明(iss_light_*)は`spawn_lights`で扱うため対象外。
    """
    names = set(SIM_MODELS) | set(_sdf_model_names())
    return sorted(names)


def available_frame_names():
    """-hのhelp文字列用。spawn_locations.yamlを都度読み直し、照明用フレーム
    (iss_light_*)は-fの対象として案内する意味が薄いため除外する。
    """
    names = {DEFAULT_FRAME}
    share_dir = get_package_share_directory('intball2_programs')
    location_path = os.path.join(share_dir, 'locations', 'spawn_locations.yaml')
    try:
        with open(location_path, 'r', encoding='utf-8') as handle:
            data = yaml.safe_load(handle) or {}
        names |= {name for name in data if not name.startswith('iss_light')}
    except (OSError, yaml.YAMLError):
        pass
    return sorted(names)


def _wrap_choices(names, width=72, indent='  '):
    return textwrap.fill(
        ', '.join(names), width=width, initial_indent=indent, subsequent_indent=indent,
    )


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description='Spawn an SDF model in Gazebo.',
        formatter_class=argparse.RawTextHelpFormatter,
    )
    parser.add_argument(
        '-m', dest='model', default=DEFAULT_MODEL,
        help='モデル名 (デフォルト: %(default)s)\n選択可能:\n' + _wrap_choices(available_model_names()),
    )
    parser.add_argument('-n', dest='name', default=None, help='モデルインスタンス名 (省略時は自動生成)')
    parser.add_argument(
        '-f', dest='frame', default=DEFAULT_FRAME,
        help='参照フレーム (デフォルト: %(default)s)\n選択可能:\n' + _wrap_choices(available_frame_names()),
    )
    parser.add_argument('-s', dest='size', nargs=3, type=float, default=list(DEFAULT_SIZE))
    parser.add_argument('-o', dest='offset', nargs=3, type=float, default=list(DEFAULT_OFFSET))
    parser.add_argument('-r', dest='rpy', nargs=3, type=float, default=list(DEFAULT_RPY))
    parser.add_argument('-c', dest='collision', action='store_true')
    parser.add_argument(
        '-d', dest='drift', nargs='?', const=DRIFT_WORLD, default=None, choices=DRIFT_MODES,
        help='spawn後はISSに固定せず漂わせる (-dのみ: %(const)s)\n'
             '  world: 初速0で放置(score_managerと同じ)\n'
             '  iss:   ISSに対して静止した初速を与えて放置',
    )
    return parser.parse_args(argv)


def _parse_args_with_legacy_fallback(argv, logger):
    if not argv or argv[0].startswith('-'):
        return parse_args(argv)
    logger.warn(
        'Positional arguments are deprecated. Use -m/-n/-f/-s/-o/-r/-c instead.'
    )
    name = argv[0]
    x = float(argv[1]) if len(argv) > 1 else 0.0
    y = float(argv[2]) if len(argv) > 2 else 0.0
    z = float(argv[3]) if len(argv) > 3 else 1.0
    parsed = parse_args([])
    parsed.name = name
    parsed.offset = [x, y, z]
    parsed.frame = ISS_TF_FRAME
    return parsed


def main():
    # rclpyの既定動作では、SIGINT受信時に自前のシグナルハンドラがcontextを即座に
    # shutdownしてしまい、以降のクリーンアップ(Marker DELETE配信・Gazeboモデル削除)が
    # 壊れたcontext相手になって失敗する。ここでは自動ハンドラを無効化し、通常の
    # KeyboardInterruptとしてPython側で受け取ってから、生きたnodeで後片付けする。
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = SpawnBoxClient()
    parsed = _parse_args_with_legacy_fallback(sys.argv[1:], node.get_logger())

    instance_name = parsed.name or f'{parsed.model}_{uuid.uuid4().hex[:8]}'

    if not node.wait_service():
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    try:
        if parsed.model in SIM_MODELS:
            meta = SIM_MODELS[parsed.model]
            if parsed.drift is not None:
                # staticなモデルは物理で動かないため、ドリフト時は非static(gravity 0)にする。
                meta = {**meta, 'static': False}
            model_xml = build_sim_model_xml(instance_name, meta, parsed.collision)
        else:
            fixed_collision_block = ASTROBEE_COLLISION_BLOCK if parsed.model == ASTROBEE_MODEL_NAME else None
            template = load_model_template(parsed.model)
            if parsed.drift is not None and '<static>true</static>' in template:
                raise RuntimeError(f'-d cannot be used with static model: {parsed.model}')
            model_xml = build_model_xml(
                template, instance_name, parsed.size, parsed.collision,
                fixed_collision_block=fixed_collision_block,
            )
        relative_pos = node.resolve_offset(parsed.frame, parsed.offset)
        if relative_pos is None:
            raise RuntimeError(f'Failed to resolve frame: {parsed.frame}')
        if not node.iss_follower.wait_until_ready():
            raise RuntimeError('Failed to get ISS pose.')
        pose = node.build_pose(relative_pos, parsed.rpy)
        ok = node.spawn(instance_name, model_xml, pose, WORLD_FRAME)
    except FileNotFoundError as exc:
        node.get_logger().error(str(exc))
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)
    except RuntimeError as exc:
        node.get_logger().error(str(exc))
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    if not ok:
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    motion = create_motion(
        parsed.drift, node, node.iss_follower, instance_name,
        relative_pos, rpy_deg_to_quaternion(*parsed.rpy),
    )
    if not motion.start():
        node.get_logger().error('Failed to start motion.')
        node.delete_model(instance_name)
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    if parsed.model in SIM_MODELS:
        meta = SIM_MODELS[parsed.model]
        build_markers = lambda pose, stamp: build_mesh_markers(  # noqa: E731
            instance_name, meta, pose, ISS_TF_FRAME, stamp
        )
    elif parsed.model == LAPTOP_MODEL_NAME:
        build_markers = lambda pose, stamp: build_mesh_markers(  # noqa: E731
            instance_name, LAPTOP_MESH_META, pose, ISS_TF_FRAME, stamp
        )
    elif parsed.model == ASTROBEE_MODEL_NAME:
        build_markers = lambda pose, stamp: build_astrobee_markers(  # noqa: E731
            instance_name, pose, ISS_TF_FRAME, stamp
        )
    elif parsed.model == BOX_MODEL_NAME:
        build_markers = lambda pose, stamp: build_box_markers(  # noqa: E731
            instance_name, parsed.size, pose, ISS_TF_FRAME, stamp, color=BOX_MARKER_COLOR
        )
    else:
        build_markers = lambda pose, stamp: build_box_markers(  # noqa: E731
            instance_name, parsed.size, pose, ISS_TF_FRAME, stamp
        )

    marker_count = 0

    def tick():
        nonlocal marker_count
        motion.tick()
        # rvizのFixed Frameはiss_bodyなので、MarkerはMotionが返すiss_body基準の姿勢で描く。
        relative_pose = motion.relative_pose()
        if relative_pose is None:
            return
        markers = build_markers(relative_pose, node.get_clock().now().to_msg())
        marker_count = len(markers)
        node.marker_pub.publish(markers)

    timer = node.create_timer(0.1, tick)

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        print('\n[Shutdown] KeyboardInterrupt received.')
    except RuntimeError as exc:
        # SIGINTがspin_once()内のC拡張呼び出し(take_message)の最中に届くと、
        # KeyboardInterruptではなくRuntimeErrorとして飛んでくることがある
        # (rclpy/pybind11側の既知の挙動。signal_handler_options=NOにしても発生しうる)。
        # 後片付け自体はこのfinallyで行うので、ここでは握りつぶして正常終了させる。
        print(f'\n[Shutdown] Received during SIGINT: {exc}')
    finally:
        timer.cancel()
        if marker_count:
            node.marker_pub.publish(build_delete_markers(instance_name, marker_count, ISS_TF_FRAME))
        print(f'[Cleanup] Attempting to delete model: {instance_name}')
        if node.delete_model(instance_name):
            print(f'[Cleanup] Deleted: {instance_name}')
        else:
            print('[Cleanup] Delete call timed out or failed (Gazebo closed?).')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
