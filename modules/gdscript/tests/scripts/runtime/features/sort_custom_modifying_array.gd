func get_numbers() -> Array:
	return range(20, 0, -1)

func test():
	var assigned := get_numbers()
	assigned.sort_custom(func(a, b):
		assigned[0] = 100 # The number 20 in the original order.
		return a < b
	)
	print(assigned)

	var appended := get_numbers()
	appended.sort_custom(func(a, b):
		if appended.size() == 20:
			appended.append(0)
		return a < b
	)
	print(appended)

	var cleared := get_numbers()
	cleared.sort_custom(func(a, b):
		cleared.clear()
		return a < b
	)
	print(cleared)
