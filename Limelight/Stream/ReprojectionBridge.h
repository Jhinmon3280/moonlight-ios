//
//  ReprojectionBridge.h
//  Moonlight (latency-hiding reprojection fork)
//
//  Glue between ControllerSupport (input side) and VideoDecoderRenderer
//  (display side). Implemented in VideoDecoderRenderer.m so no new files
//  need to be added to the Xcode project.
//

#import <Foundation/Foundation.h>

#include "Reprojection.h"

// Loads the saved reprojection profile for this game (nil -> "default").
// Call once when a stream starts.
void RpBridgeLoadProfile(NSString* appName);

// Call with player 1's final controller state right before it is sent to the
// host. Returns RP_ACT_SEND, RP_ACT_SEND_NEUTRAL or RP_ACT_SKIP.
// Thread-safe.
int RpBridgeOnControllerState(int buttonFlags, short rightStickX, short rightStickY);

// Current zoom applied to the video by reprojection (1.0 = none). Main thread.
// Touch/mouse code uses it so absolute positions still match what's on screen.
double RpBridgeDisplayScale(void);
