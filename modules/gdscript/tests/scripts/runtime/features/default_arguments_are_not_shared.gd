const READ_ONLY = []

class Receiver extends Node:
	func receive(value = "none"):
		print(value)

func output_argument_left_at_default(receiver: Node):
	receiver.propagate_call(&"receive")
	@warning_ignore("return_value_discarded")
	ResourceLoader.load_threaded_get_status("res://unknown")
	receiver.propagate_call(&"receive")

func read_only_constant():
	print(READ_ONLY)
	@warning_ignore("return_value_discarded")
	ResourceLoader.load_threaded_get_status("res://unknown")

func sign_of_zero():
	var negative := -0.0
	var curve := Curve.new()
	@warning_ignore("return_value_discarded")
	curve.add_point(Vector2(0, 0))
	print(1.0 / negative)
	print(1.0 / curve.get_point_left_tangent(0))

func test():
	var receiver := Receiver.new()
	output_argument_left_at_default(receiver)
	receiver.free()
	read_only_constant()
	sign_of_zero()
