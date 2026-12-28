func call_without_result(c: Callable):
	c.call(3000000000)

func call_with_result(c: Callable):
	var _result = c.call(3000000000)

func test():
	call_without_result(range)
	call_with_result(range)
