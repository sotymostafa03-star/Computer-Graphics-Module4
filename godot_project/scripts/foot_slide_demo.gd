@tool
extends Node3D
## Module 4 -- procedural stick figure with two movement modes.
## Legacy mode demonstrates foot sliding along +X.
## Path mode follows the same Catmull-Rom Curve3D as the camera.

@export var scripted_speed: float = 1.5
@export var stride_per_cycle: float = 1.0
@export var cycle_rate: float = 1.0
@export var loop_seconds: float = 8.0

@export_group("Spline Walking")
@export var follow_path: bool = true
@export var path_node_path: NodePath = ^"../CameraPath"
@export var ground_height: float = 0.0

const LIMB_COLOR := Color(0.91, 0.96, 0.93)
const JOINT_COLOR := Color(0.83, 0.65, 0.22)
const LIMB_RADIUS := 0.035
const TANGENT_EPSILON := 0.05

var _body: Node3D
var _hips: Node3D
var _thighs: Array[Node3D] = []
var _knees: Array[Node3D] = []
var _shoulders: Array[Node3D] = []
var _elbows: Array[Node3D] = []
var _markers: Node3D

var _path: Path3D
var _t := 0.0
var _next_footfall_t := 0.0
var _step := 0
var _path_distance := 0.0


func _ready() -> void:
	_body = Node3D.new()
	add_child(_body)
	_build_stick_figure(_body)

	_markers = Node3D.new()
	add_child(_markers)

	if follow_path:
		_markers.top_level = true
		_markers.global_transform = Transform3D.IDENTITY
		_path = get_node_or_null(path_node_path) as Path3D

		if _path == null:
			push_warning("Walker: Path3D not found. Using legacy +X movement.")
			follow_path = false
			_markers.top_level = false

	_pose(0.0)

	if follow_path:
		_update_path_position()


func _process(delta: float) -> void:
	if Engine.is_editor_hint():
		return

	if follow_path and _path != null:
		_process_path_walking(delta)
	else:
		_process_legacy_walking(delta)


# ---------------------------------------------------------------- movement modes

func _process_path_walking(delta: float) -> void:
	if _path.curve == null:
		return

	var path_length := _path.curve.get_baked_length()
	if path_length <= 0.001:
		return

	_t += delta

	# Match root travel speed to the animation's authored stride.
	var path_speed := maxf(0.0, stride_per_cycle * cycle_rate)
	var previous_distance := _path_distance
	_path_distance = fposmod(
		_path_distance + path_speed * delta,
		path_length
	)

	# Start a fresh marker trail after completing one path lap.
	if _path_distance < previous_distance:
		_clear_markers()
		_step = 0
		_next_footfall_t = _t

	_update_path_position()
	_pose(TAU * cycle_rate * _t)
	_update_footfall_markers()


func _process_legacy_walking(delta: float) -> void:
	_t += delta

	if _t > loop_seconds:
		_restart()

	_body.position.x = scripted_speed * _t
	_pose(TAU * cycle_rate * _t)

	_update_footfall_markers()


func _update_path_position() -> void:
	if _path == null or _path.curve == null:
		return

	var path_length := _path.curve.get_baked_length()
	if path_length <= 0.001:
		return

	var local_position := _path.curve.sample_baked(_path_distance)
	var world_position := _path.to_global(local_position)

	var before_distance := fposmod(
		_path_distance - TANGENT_EPSILON,
		path_length
	)
	var after_distance := fposmod(
		_path_distance + TANGENT_EPSILON,
		path_length
	)

	var before_point := _path.curve.sample_baked(before_distance)
	var after_point := _path.curve.sample_baked(after_distance)

	var local_tangent := after_point - before_point
	var world_tangent := _path.global_transform.basis * local_tangent

	if world_tangent.length_squared() < 0.000001:
		return

	world_tangent = world_tangent.normalized()

	# Project the camera's elevated path onto the ground plane.
	global_position = Vector3(
		world_position.x,
		ground_height,
		world_position.z
	)

	# The stick figure's local forward direction is +X.
	var yaw := atan2(-world_tangent.z, world_tangent.x)
	global_rotation = Vector3(0.0, yaw, 0.0)


# ---------------------------------------------------------------- footfall markers

func _update_footfall_markers() -> void:
	if cycle_rate <= 0.0:
		return

	var half_cycle := 1.0 / (2.0 * cycle_rate)

	while _t >= _next_footfall_t:
		_drop_footfall(_next_footfall_t)
		_next_footfall_t += half_cycle


func _drop_footfall(t: float) -> void:
	var marker := MeshInstance3D.new()
	var box := BoxMesh.new()
	box.size = Vector3(0.3, 0.02, 0.15)
	marker.mesh = box

	var side := 1.0 if _step % 2 == 0 else -1.0
	_step += 1

	var mat := StandardMaterial3D.new()

	if follow_path:
		# A planted marker stays in world space while the walker moves away.
		var marker_basis := Basis(Vector3.UP, global_rotation.y)
		var side_offset := marker_basis * Vector3(0.0, 0.0, 0.12 * side)

		marker.material_override = _material(Color(0.2, 0.9, 0.3))
		_markers.add_child(marker)
		marker.global_transform = Transform3D(
			marker_basis,
			global_position + side_offset + Vector3.UP * 0.01
		)
	else:
		# Original diagnostic: compare scripted root travel with animated stride.
		var animated_x := stride_per_cycle * cycle_rate * t
		var slide := scripted_speed * t - animated_x

		mat.albedo_color = (
			Color(0.9, 0.2, 0.2)
			if absf(slide) > 0.05
			else Color(0.2, 0.9, 0.3)
		)
		marker.material_override = mat
		marker.position = Vector3(animated_x, 0.01, 0.12 * side)
		_markers.add_child.call_deferred(marker)


func _clear_markers() -> void:
	for marker in _markers.get_children():
		marker.queue_free()


func _restart() -> void:
	_t = 0.0
	_next_footfall_t = 0.0
	_step = 0
	_clear_markers()


# ---------------------------------------------------------------- the figure
# About 1.8 m tall, facing +X.
# The hierarchy uses local Node3D transforms like a simple skeletal rig.

func _build_stick_figure(root: Node3D) -> void:
	_hips = _joint(root, Vector3(0, 0.95, 0))
	_bone(_hips, 0.55, true)

	var neck := _joint(_hips, Vector3(0, 0.55, 0))
	_bone(neck, 0.07, true)

	var head := MeshInstance3D.new()
	var head_mesh := SphereMesh.new()
	head_mesh.radius = 0.12
	head_mesh.height = 0.24
	head.mesh = head_mesh
	head.position = Vector3(0, 0.19, 0)
	head.material_override = _material(LIMB_COLOR)
	neck.add_child(head)

	_crossbar(neck, 0.4)
	_crossbar(_hips, 0.24)

	for side in [1.0, -1.0]:
		var shoulder := _joint(neck, Vector3(0, 0, 0.2 * side))
		_bone(shoulder, 0.3)

		var elbow := _joint(shoulder, Vector3(0, -0.3, 0))
		_bone(elbow, 0.28)

		_shoulders.append(shoulder)
		_elbows.append(elbow)

		var thigh := _joint(_hips, Vector3(0, 0, 0.12 * side))
		_bone(thigh, 0.45)

		var knee := _joint(thigh, Vector3(0, -0.45, 0))
		_bone(knee, 0.45)

		var foot := MeshInstance3D.new()
		var foot_mesh := BoxMesh.new()
		foot_mesh.size = Vector3(0.2, 0.04, 0.08)
		foot.mesh = foot_mesh
		foot.position = Vector3(0.06, -0.47, 0)
		foot.material_override = _material(LIMB_COLOR)
		knee.add_child(foot)

		_thighs.append(thigh)
		_knees.append(knee)


func _pose(phase: float) -> void:
	var s := sin(phase)

	for i in range(2):
		var sgn := 1.0 if i == 0 else -1.0
		var leg_phase := phase + (0.0 if i == 0 else PI)

		_thighs[i].rotation.z = 0.45 * sgn * s
		_knees[i].rotation.z = -0.63 * maxf(0.0, cos(leg_phase))
		_shoulders[i].rotation.z = -0.35 * sgn * s
		_elbows[i].rotation.z = 0.35

	_hips.position.y = 0.95 + 0.03 * absf(cos(phase))


func _joint(parent: Node3D, pos: Vector3) -> Node3D:
	var joint := Node3D.new()
	joint.position = pos
	parent.add_child(joint)

	var ball := MeshInstance3D.new()
	var ball_mesh := SphereMesh.new()
	ball_mesh.radius = LIMB_RADIUS * 1.5
	ball_mesh.height = LIMB_RADIUS * 3.0
	ball.mesh = ball_mesh
	ball.material_override = _material(JOINT_COLOR)
	joint.add_child(ball)

	return joint


func _bone(parent: Node3D, length: float, up: bool = false) -> void:
	var mesh_instance := MeshInstance3D.new()
	var cylinder := CylinderMesh.new()
	cylinder.top_radius = LIMB_RADIUS
	cylinder.bottom_radius = LIMB_RADIUS
	cylinder.height = length
	mesh_instance.mesh = cylinder
	mesh_instance.position = Vector3(
		0.0,
		length * 0.5 if up else -length * 0.5,
		0.0
	)
	mesh_instance.material_override = _material(LIMB_COLOR)
	parent.add_child(mesh_instance)


func _crossbar(parent: Node3D, width: float) -> void:
	var mesh_instance := MeshInstance3D.new()
	var cylinder := CylinderMesh.new()
	cylinder.top_radius = LIMB_RADIUS
	cylinder.bottom_radius = LIMB_RADIUS
	cylinder.height = width
	mesh_instance.mesh = cylinder
	mesh_instance.rotation.x = PI / 2.0
	mesh_instance.material_override = _material(LIMB_COLOR)
	parent.add_child(mesh_instance)


func _material(color: Color) -> StandardMaterial3D:
	var mat := StandardMaterial3D.new()
	mat.albedo_color = color
	return mat
