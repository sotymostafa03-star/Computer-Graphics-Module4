@tool
extends Node3D
## Module 4 Lab 3:
## Euler YXZ gimbal-lock demonstration vs Quaternion Slerp.

const SPINE_LENGTH := 1.5
const SPINE_RADIUS := 0.16

var _euler_spine: Node3D
var _quat_spine: Node3D
var _time := 0.0

var _q_start: Quaternion
var _q_end: Quaternion


func _ready() -> void:
	_euler_spine = _make_spine(
		Vector3(-2.0, 0.0, 0.0),
		Color(0.9, 0.3, 0.2)
	)

	_quat_spine = _make_spine(
		Vector3(2.0, 0.0, 0.0),
		Color(0.2, 0.7, 0.9)
	)

	_q_start = _rotation_yxz(-25.0, 0.0, 0.0)
	_q_end = _rotation_yxz(25.0, 120.0, 35.0)


func _process(delta: float) -> void:
	if Engine.is_editor_hint():
		return

	_time += delta

	# Euler YXZ: middle X rotation is fixed at 90 degrees.
	# Yaw and roll change independently as inputs,
	# but at gimbal lock they become coupled.
	var pitch := 90.0
	var yaw := 30.0 * sin(_time)
	var roll := 20.0 * cos(_time)

	var euler_rotation := Vector3(
		deg_to_rad(pitch),
		deg_to_rad(yaw),
		deg_to_rad(roll)
	)

	_euler_spine.basis = Basis.from_euler(
		euler_rotation,
		EULER_ORDER_YXZ
	)

	# Quaternion Slerp: smooth interpolation between orientations.
	var blend := (sin(_time) + 1.0) * 0.5
	var interpolated := _q_start.slerp(_q_end, blend)
	_quat_spine.basis = Basis(interpolated)


func _rotation_yxz(
	pitch_degrees: float,
	yaw_degrees: float,
	roll_degrees: float
) -> Quaternion:
	var euler := Vector3(
		deg_to_rad(pitch_degrees),
		deg_to_rad(yaw_degrees),
		deg_to_rad(roll_degrees)
	)

	return Basis.from_euler(
		euler,
		EULER_ORDER_YXZ
	).get_rotation_quaternion()


func _make_spine(
	offset: Vector3,
	spine_color: Color
) -> Node3D:
	var root := Node3D.new()
	root.position = offset
	add_child(root)

	var torso := MeshInstance3D.new()
	var cylinder := CylinderMesh.new()
	cylinder.top_radius = SPINE_RADIUS
	cylinder.bottom_radius = SPINE_RADIUS * 0.8
	cylinder.height = SPINE_LENGTH
	torso.mesh = cylinder
	torso.position.y = SPINE_LENGTH * 0.5

	var material := StandardMaterial3D.new()
	material.albedo_color = spine_color
	torso.material_override = material
	root.add_child(torso)

	var joint := MeshInstance3D.new()
	var sphere := SphereMesh.new()
	sphere.radius = SPINE_RADIUS * 1.4
	sphere.height = SPINE_RADIUS * 2.8
	joint.mesh = sphere
	joint.position.y = SPINE_LENGTH
	joint.material_override = material
	root.add_child(joint)

	return root
