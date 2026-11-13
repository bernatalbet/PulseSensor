/*
 * ASCII data stream. Line format (one per frame / divider):
 *
 *   $D,seq,t_ms,pA1..pC3,ax,ay,az,gx,gy,gz,
 *      As_x,As_y,As_z,As_a, Ap_x,Ap_y,Ap_z,Ap_a, (B..., C...),flags
 *
 *   s = shaft TMAG (lane x1), p = platform TMAG (lane x2), a = angle 1/16 deg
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
