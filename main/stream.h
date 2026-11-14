/*
 * ASCII data stream. Line format (one per frame / divider):
 *
 *   $D,seq,t_us,pA1..pC3,ax,ay,az,gx,gy,gz,
 *      As_x,As_y,As_z,As_a, Ap_x,Ap_y,Ap_z,Ap_a, (B..., C...),
 *      A_xs,A_xp,A_f,A_duty,A_mode,A_fault, (B..., C...), flags
 *
 *   t_us = trigger instant of the pressure in the frame (200 Hz, fixed)
 *   xs/xp = cord position from shaft / platform sensor, 0.01 mm (-32768 = n/a)
 *   f     = force estimate, 0.01 N (-32768 = n/a)
 *   mode/fault = ctrl_mode_t / CF_* bits (main/ctrl.h)
 *
 *   s = shaft TMAG (lane x1), p = platform TMAG (lane x3), a = angle 1/16 deg
 *   flags (hex): bits 0-8 pressure NACK, 9-17 pressure stale,
 *                18-26 TMAG NACK (lane bits), 27 IMU error, 28 frames dropped
 *
 * "#HDR ..." and "#SCALE ..." lines are sent when the stream starts.
 */
#pragma once
#include <stdbool.h>
#include "esp_err.h"
#include "proto.h"

esp_err_t stream_init(void);
esp_err_t stream_start(proto_io_t *sink, int divider);
void      stream_stop(void);
bool      stream_active(void);
proto_io_t *stream_sink(void);
