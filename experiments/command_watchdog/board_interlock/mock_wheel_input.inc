// Inputs are independent of command packets, readback and motor state.
static bool wheel_stop_ready() { return stop_signal; }
#ifndef MOVEIT_BUTTON_TRIAL
static bool wheel_approval_high() { return approval_signal; }
#endif
