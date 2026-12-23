// current_controller.h
//
// A discrete PI current controller written the way embedded C++ usually is:
// parameters and state live in plain structs owned by the caller, and the
// controller is advanced once per sample with a `step` call. Nothing is
// global, so any number of controller instances (or Monte Carlo runs on
// different threads) can run side by side.
//
// The C ABI below (`extern "C"`) is what Julia calls through `ccall`. The
// implementation behind it is ordinary C++.
#pragma once

#ifdef _WIN32
#define CC_EXPORT __declspec(dllexport)
#else
#define CC_EXPORT __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

// Tunables, set once before the run.
typedef struct {
    double kp;     // proportional gain              [V/A]
    double ki;     // integral gain                  [V/(A s)]
    double Ts;     // sample period                  [s]
    double v_max;  // output limit, symmetric        [V]
} CurrentCtrlParams;

// Controller memory, carried from one sample to the next.
typedef struct {
    double integ;  // integrator state               [V]
} CurrentCtrlState;

// Advance the controller one sample. Returns the voltage command and updates
// `state` in place.
CC_EXPORT double current_ctrl_step(const CurrentCtrlParams* params,
                                   CurrentCtrlState* state,
                                   double i_ref, double i_meas);

// Library version, handy to show the DLL really is the one being called.
CC_EXPORT int current_ctrl_version(void);

#ifdef __cplusplus
}
#endif
