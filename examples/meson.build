exe_arm_authorizer = executable('arm-authorizer',
        ['arm-authorizer.cpp'],
        include_directories: [mavlink_inc, src_inc],
        install: false,
)

heartbeat_print = executable('heartbeat-print',
        ['heartbeat-print.cpp'],
        include_directories: [mavlink_inc, src_inc],
        install: false,
)

# polls a timerfd itself: only with the system's timerfd
if epoll_impl == 'system'
px4_offboard_mode = executable('px4-offboard-mode',
        ['px4-offboard-mode.cpp'],
        include_directories: [mavlink_inc, src_inc],
        link_with: libcommon_private,
        install: false,
)
endif
