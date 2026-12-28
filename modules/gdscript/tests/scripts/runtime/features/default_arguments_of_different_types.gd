const TYPED_ARRAY: Array[int] = []
const PLAIN_ARRAY: Array = []
const TYPED_DICTIONARY: Dictionary[int, int] = {}
const PLAIN_DICTIONARY: Dictionary = {}

func test():
	# The default arguments of these are empty arrays with different element types.
	var query := PhysicsRayQueryParameters3D.create(Vector3.ZERO, Vector3.ONE)
	var arrays := []
	@warning_ignore("return_value_discarded")
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = PackedVector3Array([Vector3.ZERO, Vector3.ONE, Vector3.UP])
	var mesh := ArrayMesh.new()
	mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
	print(query.exclude.get_typed_builtin() == TYPE_RID)
	print(mesh.get_surface_count())

	print(PLAIN_ARRAY.is_typed())
	print(TYPED_ARRAY.is_typed())
	print(PLAIN_DICTIONARY.is_typed())
	print(TYPED_DICTIONARY.is_typed())
