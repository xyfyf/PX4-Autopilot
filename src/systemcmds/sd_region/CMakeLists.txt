px4_add_module(
	MODULE systemcmds__sd_region
	MAIN sd_region
	STACK_MAIN 3000
	SRCS
		sd_region.cpp
	DEPENDS
	)
