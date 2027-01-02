#ifndef F413_MOTION_POLICY_H
#define F413_MOTION_POLICY_H

/* Explicit opt-ins after the mini_r2 57a9c3b (2026-08-29) motion baseline.
 * Never use a model-number comparison or an ALL mask in a machine profile:
 * adding an experiment must not opt another machine into new motion behavior.
 * These are compiled policy choices, not mutable NVM/run-mode settings. */
#define F413_MOTION_IMU_16G                 (1U << 0)
#define F413_MOTION_SETTLED_STOP            (1U << 1)
#define F413_MOTION_FRONT_RECOVERY          (1U << 2)
#define F413_MOTION_SEARCH_DISTANCE         (1U << 3)
#define F413_MOTION_PARAMETER_LIMITS        (1U << 4)
#define F413_MOTION_CASE0_TURN_SPEED        (1U << 5)
#define F413_MOTION_CASE0_LONG_R180         (1U << 6)
#define F413_MOTION_MODE2_CASE6_SAVED_MAZE   (1U << 7)
#define F413_MOTION_CHAINED_FRONT_ENTRY     (1U << 8)
#define F413_MOTION_MODE4_180_LEAD          (1U << 9)
#define F413_MOTION_MODE4_180_TRAJECTORY_FF (1U << 10)
#define F413_MOTION_CHAINED_OFFSET_WALL_END (1U << 11)
#define F413_MOTION_CHAINED_SHORT_WALL_END  (1U << 12)
#define F413_MOTION_SHORT_WALL_END_ALL      (1U << 13)
#define F413_MOTION_PATH_GOAL_STOP          (1U << 14)
/* Bits 15 and 16 retired (temporary no-wall and front-off experiments). */
#define F413_MOTION_TURN_RESET_VELOCITY_I   (1U << 17)
#define F413_MOTION_MODE2_CASE4_RETURN      (1U << 18)
#define F413_MOTION_PATH_SLOW_APPROACH      (1U << 19)
#define F413_MOTION_PATH_HEADING_PRIORITY   (1U << 20)
#define F413_MOTION_MODE2_BOUNDED_WALL_END  (1U << 21)
#define F413_MOTION_SHARED_TURNS            (1U << 22)
#define F413_MOTION_FULL_SPEED_FEEDBACK     (1U << 23)
#define F413_MOTION_DRIVE_VOLTAGE            (1U << 24)
#define F413_MOTION_KNOWN_FEATURES          (0x1FE7FFFU)

/* params.h supplies either a literal host profile or the boot-selected alias. */
#define F413_MOTION_ENABLED(feature) (((F413_MOTION_FEATURES) & (feature)) != 0U)

#endif
