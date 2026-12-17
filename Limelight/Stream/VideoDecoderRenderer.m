//
//  VideoDecoderRenderer.m
//  Moonlight
//
//  Created by Cameron Gutman on 10/18/14.
//  Copyright (c) 2014 Moonlight Stream. All rights reserved.
//

#import "VideoDecoderRenderer.h"
#import "StreamView.h"

#if !__has_include(<libavcodec/avcodec.h>)
#error "Missing dependencies. Please run 'python3 setup-deps.py' to fetch prebuilt libraries."
#endif
#include <libavcodec/avcodec.h>
#include <libavcodec/cbs.h>
#include <libavcodec/cbs_av1.h>
#include <libavformat/avio.h>
#include <libavutil/mem.h>

// Private libavformat API for writing the AV1 Codec Configuration Box
extern int ff_isom_write_av1c(AVIOContext *pb, const uint8_t *buf, int size,
                              int write_seq_header);

#pragma mark - Reprojection shared state

#import "ReprojectionBridge.h"
#include "ReprojectionCalib.h"
#include <pthread.h>
@import VideoToolbox;

// The portable core uses its own button bits; make sure they match Moonlight's
#if (RP_BTN_UP != UP_FLAG) || (RP_BTN_DOWN != DOWN_FLAG) || (RP_BTN_LEFT != LEFT_FLAG) || \
    (RP_BTN_RIGHT != RIGHT_FLAG) || (RP_BTN_LS_CLK != LS_CLK_FLAG) || (RP_BTN_RS_CLK != RS_CLK_FLAG) || \
    (RP_BTN_LB != LB_FLAG) || (RP_BTN_RB != RB_FLAG) || (RP_BTN_A != A_FLAG) || (RP_BTN_B != B_FLAG) || \
    (RP_BTN_X != X_FLAG) || (RP_BTN_Y != Y_FLAG)
#error "Reprojection button bits don't match moonlight-common-c"
#endif

static pthread_mutex_t s_rpLock = PTHREAD_MUTEX_INITIALIZER;
static RpConfig s_rpConfig;
static RpHistory s_rpHistory;
static RpMenu s_rpMenu;
static NSString* s_rpProfile = @"default";
static double s_rpDisplayScale = 1.0;   // main thread only
static RpCalib s_rpCal;                 // auto-calibration recording (guarded by s_rpLock)
static RpAutoZoom s_rpAutoZoom;         // auto zoom learning (guarded by s_rpLock)
static CFTimeInterval s_rpAutoZoomLast; // main thread only
static float s_rpAutoZoomSaved;         // margin last written to the profile (guarded by s_rpLock)

double RpBridgeDisplayScale(void)
{
    return s_rpDisplayScale;
}

static NSString* RpDefaultsKey(NSString* profile)
{
    return [@"ReprojectionProfile." stringByAppendingString:profile];
}

void RpBridgeLoadProfile(NSString* appName)
{
    if (appName.length == 0) {
        appName = @"default";
    }

    RpConfig cfg;
    rp_config_defaults(&cfg);

    NSDictionary* saved = [[NSUserDefaults standardUserDefaults] dictionaryForKey:RpDefaultsKey(appName)];
    if (saved != nil) {
#define RP_LOAD_INT(field) if ([saved[@#field] isKindOfClass:[NSNumber class]]) cfg.field = [saved[@#field] intValue]
#define RP_LOAD_FLOAT(field) if ([saved[@#field] isKindOfClass:[NSNumber class]]) cfg.field = [saved[@#field] floatValue]
        RP_LOAD_INT(enabled);
        RP_LOAD_FLOAT(yawSpeedDeg);
        RP_LOAD_FLOAT(pitchSpeedDeg);
        RP_LOAD_FLOAT(hfovDeg);
        RP_LOAD_FLOAT(deadzone);
        RP_LOAD_FLOAT(curveExp);
        RP_LOAD_INT(invertY);
        RP_LOAD_FLOAT(latencyOffsetMs);
        RP_LOAD_FLOAT(marginPct);
        RP_LOAD_INT(edgeZoom);
        RP_LOAD_INT(showDebug);
        RP_LOAD_FLOAT(viewFovDeg);
        RP_LOAD_INT(autoMargin);
        RP_LOAD_FLOAT(hudMaxPct);
        RP_LOAD_FLOAT(baseFovDeg);
#undef RP_LOAD_INT
#undef RP_LOAD_FLOAT
    }
    rp_config_sanitize(&cfg);

    pthread_mutex_lock(&s_rpLock);
    s_rpConfig = cfg;
    rp_history_reset(&s_rpHistory);
    rp_menu_reset(&s_rpMenu);
    rp_az_reset(&s_rpAutoZoom);   // learns fresh each stream, starting from the saved zoom
    s_rpAutoZoomSaved = cfg.marginPct;
    s_rpProfile = [appName copy];
    pthread_mutex_unlock(&s_rpLock);

    Log(LOG_I, @"Reprojection profile '%@' loaded (enabled=%d)", appName, cfg.enabled);
}

static void RpSaveProfile(const RpConfig* cfg, NSString* profile)
{
    NSDictionary* dict = @{
        @"enabled": @(cfg->enabled),
        @"yawSpeedDeg": @(cfg->yawSpeedDeg),
        @"pitchSpeedDeg": @(cfg->pitchSpeedDeg),
        @"hfovDeg": @(cfg->hfovDeg),
        @"deadzone": @(cfg->deadzone),
        @"curveExp": @(cfg->curveExp),
        @"invertY": @(cfg->invertY),
        @"latencyOffsetMs": @(cfg->latencyOffsetMs),
        @"marginPct": @(cfg->marginPct),
        @"edgeZoom": @(cfg->edgeZoom),
        @"showDebug": @(cfg->showDebug),
        @"viewFovDeg": @(cfg->viewFovDeg),
        @"autoMargin": @(cfg->autoMargin),
        @"hudMaxPct": @(cfg->hudMaxPct),
        @"baseFovDeg": @(cfg->baseFovDeg),
    };
    [[NSUserDefaults standardUserDefaults] setObject:dict forKey:RpDefaultsKey(profile)];
}

int RpBridgeOnControllerState(int buttonFlags, short rightStickX, short rightStickY)
{
    uint64_t nowUs = LiGetMicroseconds();

    pthread_mutex_lock(&s_rpLock);
    int action = rp_menu_on_input(&s_rpMenu, &s_rpConfig, buttonFlags);
    float sx = 0.0f, sy = 0.0f;   // the host sees a released stick while the menu holds input back
    if (action == RP_ACT_SEND) {
        sx = rp_axis_from_raw(rightStickX);
        sy = rp_axis_from_raw(rightStickY);
    }
    rp_history_push(&s_rpHistory, nowUs, sx, sy);
    rp_cal_add_stick(&s_rpCal, nowUs, sx, sy);   // no-op unless calibrating
    pthread_mutex_unlock(&s_rpLock);

    return action;
}

#pragma mark - Auto-calibration decoder

// Per-session state used only on VideoToolbox's output thread
typedef struct {
    RpSmallFrame frames[2];          // working copies of the previous and current frame
    int curIndex;
    int havePrev;
    uint64_t prevContentUs;
    uint8_t mask[RP_SW * RP_SH];     // scratch for static-pixel detection
    uint8_t hudSmall[RP_HUD_W * RP_HUD_H];
    RpHudAccum hud;                  // HUD detection (read on the main thread once decoding stops)
} RpCalDecodeCtx;

enum {
    RP_CAL_IDLE = 0,
    RP_CAL_WAIT_IDR,     // asked the host for a keyframe to start decoding from
    RP_CAL_RECORDING,    // player looks around, we measure motion
    RP_CAL_FITTING,      // crunching numbers on a background queue
    RP_CAL_RESULT,       // showing the result for a few seconds
};

static void RpCalDecodeOutput(void* decompressionOutputRefCon, void* sourceFrameRefCon,
                              OSStatus status, VTDecodeInfoFlags infoFlags,
                              CVImageBufferRef imageBuffer, CMTime presentationTimeStamp,
                              CMTime presentationDuration)
{
    RpCalDecodeCtx* ctx = (RpCalDecodeCtx*)decompressionOutputRefCon;
    uint64_t contentUs = (uint64_t)(uintptr_t)sourceFrameRefCon;
    if (status != noErr || imageBuffer == NULL || ctx == NULL) {
        return;
    }
    
    OSType fmt = CVPixelBufferGetPixelFormatType(imageBuffer);
    int bytesPerSample;
    switch (fmt) {
        case kCVPixelFormatType_420YpCbCr8BiPlanarFullRange:
        case kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange:
            bytesPerSample = 1;
            break;
        case kCVPixelFormatType_420YpCbCr10BiPlanarFullRange:
        case kCVPixelFormatType_420YpCbCr10BiPlanarVideoRange:
            bytesPerSample = 2;
            break;
        default:
            return;   // unexpected format: skip the frame
    }
    
    if (CVPixelBufferLockBaseAddress(imageBuffer, kCVPixelBufferLock_ReadOnly) != kCVReturnSuccess) {
        return;
    }
    const uint8_t* luma = CVPixelBufferGetBaseAddressOfPlane(imageBuffer, 0);
    int w = (int)CVPixelBufferGetWidthOfPlane(imageBuffer, 0);
    int h = (int)CVPixelBufferGetHeightOfPlane(imageBuffer, 0);
    size_t rowBytes = CVPixelBufferGetBytesPerRowOfPlane(imageBuffer, 0);
    
    RpSmallFrame* cur = &ctx->frames[ctx->curIndex];
    RpSmallFrame* prev = &ctx->frames[ctx->curIndex ^ 1];
    rp_small_from_luma(luma, w, h, rowBytes, bytesPerSample, cur);
    CVPixelBufferUnlockBaseAddress(imageBuffer, kCVPixelBufferLock_ReadOnly);
    if (!cur->valid) {
        return;
    }
    
    // Motion since the previous frame (static HUD/character pixels left out)
    RpFlowResult flow;
    memset(&flow, 0, sizeof(flow));
    BOOL measured = NO;
    if (ctx->havePrev && contentUs > ctx->prevContentUs) {
        rp_flow_measure_pair(prev, cur, ctx->mask, &flow);
        measured = YES;
    }
    
    // HUD detection: detail that stays put while the picture moves
    rp_hud_from_small(cur, ctx->hudSmall);
    rp_hud_add(&ctx->hud, ctx->hudSmall, measured ? fabs(flow.dx) + fabs(flow.dy) : 0.0);
    
    if (measured) {
        pthread_mutex_lock(&s_rpLock);
        rp_cal_add_flow(&s_rpCal, ctx->prevContentUs, contentUs, &flow);
        pthread_mutex_unlock(&s_rpLock);
    }
    ctx->havePrev = 1;
    ctx->prevContentUs = contentUs;
    ctx->curIndex ^= 1;
}

@implementation VideoDecoderRenderer {
    StreamView* _view;
    id<ConnectionCallbacks> _callbacks;

    AVSampleBufferDisplayLayer* displayLayer;
    int videoFormat;
    int frameRate;
    
    NSMutableArray *parameterSetBuffers;
    NSData *masteringDisplayColorVolume;
    NSData *contentLightLevelInfo;
    CMVideoFormatDescriptionRef formatDesc;
    
    CADisplayLink* _displayLink;
    BOOL framePacing;
    
    // Reprojection: timing of the frame currently on screen + overlay
    BOOL _rpHaveFrame;
    RpClockSync _rpClock;
    CADisplayLink* _rpDisplayLink;   // shifts the image at full screen refresh
    uint64_t _rpFrameRecvUs;
    double _rpFrameHostMs;
    UIView* _rpOverlay;
    UILabel* _rpLabel;
    NSString* _rpLabelText;
    CFTimeInterval _rpLastDebugUpdate;
    CFTimeInterval _rpHintUntil;
    
    // Auto-calibration (main thread, except the decode context)
    int _rpCalState;
    VTDecompressionSessionRef _rpCalSession;
    RpCalDecodeCtx* _rpCalCtx;
    CFTimeInterval _rpCalResultUntil;
    NSString* _rpCalMessage;
    double _rpLastWindowMs;          // latest latency window (for calibration's border estimate)
    double _rpFreeX, _rpFreeY;       // empty screen space beside/above the video (fraction per side)
}

- (void)reinitializeDisplayLayer
{
    CALayer *oldLayer = displayLayer;
    
    displayLayer = [[AVSampleBufferDisplayLayer alloc] init];
    displayLayer.backgroundColor = [UIColor blackColor].CGColor;
    
    // Ensure the AVSampleBufferDisplayLayer is sized to the video region that
    // StreamView uses for computing video-relative touch locations, which also
    // honors the user's video scaling preference. We used to use
    // AVLayerVideoGravityResizeAspect, but that respects the PAR encoded in the
    // SPS which causes our computed video-relative touch location to be wrong in
    // StreamView if the aspect ratio of the host desktop doesn't match the aspect
    // ratio of the stream.
    CGSize videoSize = [_view getVideoAreaSize];
    displayLayer.position = CGPointMake(CGRectGetMidX(_view.bounds), CGRectGetMidY(_view.bounds));
    displayLayer.bounds = CGRectMake(0, 0, videoSize.width, videoSize.height);
    displayLayer.videoGravity = AVLayerVideoGravityResize;

    // Hide the layer until we get an IDR frame. This ensures we
    // can see the loading progress label as the stream is starting.
    displayLayer.hidden = YES;
    
    if (oldLayer != nil) {
        // Switch out the old display layer with the new one
        [_view.layer replaceSublayer:oldLayer with:displayLayer];
    }
    else {
        [_view.layer addSublayer:displayLayer];
    }
    
    if (formatDesc != nil) {
        CFRelease(formatDesc);
        formatDesc = nil;
    }
}

- (id)initWithView:(StreamView*)view callbacks:(id<ConnectionCallbacks>)callbacks useFramePacing:(BOOL)useFramePacing
{
    self = [super init];
    
    _view = view;
    _callbacks = callbacks;
    framePacing = useFramePacing;
    
    parameterSetBuffers = [[NSMutableArray alloc] init];
    
    [self reinitializeDisplayLayer];
    
    return self;
}

- (void)setupWithVideoFormat:(int)videoFormat width:(int)videoWidth height:(int)videoHeight frameRate:(int)frameRate
{
    self->videoFormat = videoFormat;
    self->frameRate = frameRate;
}

- (CADisplayLink*)createDisplayLink
{
    if (@available(iOS 27.0, tvOS 27.0, *)) {
        // Prefer a display link from our window scene, which is retargeted if the scene
        // moves to another display (like when an iPhone Duo is folded or unfolded)
        UIWindowScene* windowScene = _view.window.windowScene;
        if (windowScene != nil) {
            CADisplayLink* displayLink = [windowScene displayLinkWithTarget:self selector:@selector(displayLinkCallback:)];
            if (displayLink != nil) {
                return displayLink;
            }
        }
    }
    return [CADisplayLink displayLinkWithTarget:self selector:@selector(displayLinkCallback:)];
}

- (void)start
{
    // We're called on a thread inside common, but we need the main thread to get our
    // window scene. The display link fires on the main thread, so this also ensures we
    // don't race with stop, which is always called after start.
    dispatch_async(dispatch_get_main_queue(), ^{
        self->_displayLink = [self createDisplayLink];
        self->_displayLink.preferredFrameRateRange = CAFrameRateRangeMake(self->frameRate, self->frameRate, self->frameRate);
        [self->_displayLink addToRunLoop:[NSRunLoop mainRunLoop] forMode:NSDefaultRunLoopMode];
        
        // Reprojection: if the screen refreshes faster than the stream (e.g. 60 fps on a
        // 120 Hz ProMotion display), update the shift on every refresh. Between video
        // frames the shift keeps growing with the frame's age, which fills in motion.
        NSInteger maxFps = 60;
        UIScreen* screen = self->_view.window.windowScene.screen;
        if (screen != nil) {
            maxFps = screen.maximumFramesPerSecond;
        }
        if (maxFps > self->frameRate) {
            self->_rpDisplayLink = [CADisplayLink displayLinkWithTarget:self selector:@selector(reprojectionLinkCallback:)];
            self->_rpDisplayLink.preferredFrameRateRange = CAFrameRateRangeMake((float)maxFps, (float)maxFps, (float)maxFps);
            [self->_rpDisplayLink addToRunLoop:[NSRunLoop mainRunLoop] forMode:NSDefaultRunLoopMode];
        }
    });
}

// TODO: Refactor this
int DrSubmitDecodeUnit(PDECODE_UNIT decodeUnit);

- (void)displayLinkCallback:(CADisplayLink *)sender
{
    VIDEO_FRAME_HANDLE handle;
    PDECODE_UNIT du;
    
    while (LiPollNextVideoFrame(&handle, &du)) {
        LiCompleteVideoFrame(handle, DrSubmitDecodeUnit(du));
        
        if (framePacing) {
            // Calculate the actual display refresh rate
            CFTimeInterval frameDuration = _displayLink.targetTimestamp - _displayLink.timestamp;
            double displayRefreshRate = frameDuration > 0 ? (1.0 / frameDuration) : 0.0;
            
            // Only pace frames if the display refresh rate is >= 90% of our stream frame rate.
            // Battery saver, accessibility settings, or device thermals can cause the actual
            // refresh rate of the display to drop below the physical maximum.
            if (displayRefreshRate >= frameRate * 0.9f) {
                // Keep one pending frame to smooth out gaps due to
                // network jitter at the cost of 1 frame of latency
                if (LiGetPendingVideoFrames() == 1) {
                    break;
                }
            }
        }
    }
    
    [self updateReprojection:sender];
}

#pragma mark - Auto-calibration

- (void)dealloc
{
    [self calibrationTeardownSession];
    free(_rpCalCtx);
}

// Content time of the frame just submitted: when the host had seen input up to,
// on our clock, before the user's latency offset (which calibration measures).
- (uint64_t)calibrationContentTimeUs
{
    uint32_t rttMs = 0;
    if (!LiGetEstimatedRttInfo(&rttMs, NULL)) {
        rttMs = 0;
    }
    uint64_t backUs = (uint64_t)((rttMs + _rpFrameHostMs) * 1000.0);
    return _rpFrameRecvUs > backUs ? _rpFrameRecvUs - backUs : 0;
}

- (void)calibrationTeardownSession
{
    if (_rpCalSession != NULL) {
        VTDecompressionSessionWaitForAsynchronousFrames(_rpCalSession);
        VTDecompressionSessionInvalidate(_rpCalSession);
        CFRelease(_rpCalSession);
        _rpCalSession = NULL;
    }
}

// Stops recording stick input (safe to call any time)
- (void)calibrationEndRecording
{
    pthread_mutex_lock(&s_rpLock);
    s_rpCal.active = 0;
    pthread_mutex_unlock(&s_rpLock);
}

- (void)calibrationFail:(NSString*)message link:(CADisplayLink*)link
{
    [self calibrationTeardownSession];
    [self calibrationEndRecording];
    _rpCalMessage = message;
    _rpCalState = RP_CAL_RESULT;
    _rpCalResultUntil = link != nil ? link.timestamp + 8.0 : CACurrentMediaTime() + 8.0;
}

- (BOOL)calibrationCreateSession
{
    if (formatDesc == NULL) {
        return NO;
    }
    if (_rpCalCtx == NULL) {
        _rpCalCtx = calloc(1, sizeof(RpCalDecodeCtx));
        if (_rpCalCtx == NULL) {
            return NO;
        }
    }
    memset(_rpCalCtx, 0, sizeof(*_rpCalCtx));
    rp_hud_reset(&_rpCalCtx->hud);
    
    VTDecompressionOutputCallbackRecord cb = { RpCalDecodeOutput, _rpCalCtx };
    // Ask for 8-bit luma; if the decoder can't convert (e.g. some HDR streams),
    // fall back to its native format, which the callback also understands.
    NSDictionary* attrs = @{ (id)kCVPixelBufferPixelFormatTypeKey: @(kCVPixelFormatType_420YpCbCr8BiPlanarFullRange) };
    OSStatus st = VTDecompressionSessionCreate(kCFAllocatorDefault, formatDesc, NULL,
                                               (__bridge CFDictionaryRef)attrs, &cb, &_rpCalSession);
    if (st != noErr) {
        _rpCalSession = NULL;
        st = VTDecompressionSessionCreate(kCFAllocatorDefault, formatDesc, NULL, NULL, &cb, &_rpCalSession);
    }
    if (st != noErr) {
        Log(LOG_E, @"Reprojection calibration: decoder creation failed: %d", (int)st);
        _rpCalSession = NULL;
        return NO;
    }
    return YES;
}

// Called from submitDecodeBuffer (main thread) with each frame sent to the display
- (void)calibrationSubmitSample:(CMSampleBufferRef)sampleBuffer isIdr:(BOOL)isIdr
{
    if (_rpCalState == RP_CAL_WAIT_IDR) {
        if (!isIdr) {
            return;   // decoding has to start at a keyframe
        }
        if (![self calibrationCreateSession]) {
            [self calibrationFail:@"Auto-calibrate: couldn't start the video decoder. Try again." link:nil];
            return;
        }
        // Start recording, beginning with the stick value currently in effect
        pthread_mutex_lock(&s_rpLock);
        float x = s_rpHistory.baseX, y = s_rpHistory.baseY;
        if (s_rpHistory.count > 0) {
            const RpSample* last = rp_history_at(&s_rpHistory, s_rpHistory.count - 1);
            x = last->x;
            y = last->y;
        }
        rp_cal_start(&s_rpCal, LiGetMicroseconds(), x, y);
        pthread_mutex_unlock(&s_rpLock);
        _rpCalState = RP_CAL_RECORDING;
    }
    
    if (_rpCalState != RP_CAL_RECORDING || _rpCalSession == NULL) {
        return;
    }
    if (isIdr && !VTDecompressionSessionCanAcceptFormatDescription(_rpCalSession, formatDesc)) {
        [self calibrationFail:@"Auto-calibrate stopped: the stream format changed. Try again." link:nil];
        return;
    }
    
    uint64_t contentUs = [self calibrationContentTimeUs];
    VTDecodeInfoFlags infoFlags = 0;
    OSStatus st = VTDecompressionSessionDecodeFrame(_rpCalSession, sampleBuffer,
                                                    kVTDecodeFrame_EnableAsynchronousDecompression |
                                                    kVTDecodeFrame_1xRealTimePlayback,
                                                    (void*)(uintptr_t)contentUs, &infoFlags);
    if (st != noErr) {
        // Decoding reference chain is broken; need a new keyframe
        Log(LOG_W, @"Reprojection calibration: decode failed: %d", (int)st);
        [self calibrationTeardownSession];
        _rpCalState = RP_CAL_WAIT_IDR;
        _rpCalResultUntil = CACurrentMediaTime() + 5.0;   // restart the keyframe timeout
        pthread_mutex_lock(&s_rpLock);
        s_rpCal.active = 0;
        pthread_mutex_unlock(&s_rpLock);
        LiRequestIdrFrame();
    }
}

// Drives the calibration state machine; returns overlay text or nil
- (NSString*)calibrationTick:(CADisplayLink*)link requested:(BOOL)requested hfov:(float)hfovDeg
{
    if (requested && (_rpCalState == RP_CAL_IDLE || _rpCalState == RP_CAL_RESULT)) {
        if (formatDesc == NULL) {
            [self calibrationFail:@"Auto-calibrate: no video yet. Try again in a moment." link:link];
        }
        else {
            _rpCalState = RP_CAL_WAIT_IDR;
            _rpCalResultUntil = link.timestamp + 5.0;   // give up waiting for a keyframe after 5 s
            LiRequestIdrFrame();
        }
    }
    
    switch (_rpCalState) {
        case RP_CAL_WAIT_IDR:
            if (link.timestamp > _rpCalResultUntil) {
                [self calibrationFail:@"Auto-calibrate: the PC didn't send a keyframe. Try again." link:link];
                return _rpCalMessage;
            }
            return @"AUTO-CALIBRATE: starting...";
            
        case RP_CAL_RECORDING: {
            pthread_mutex_lock(&s_rpLock);
            uint64_t nowUs = LiGetMicroseconds();
            BOOL done = rp_cal_done(&s_rpCal, nowUs);
            int secondsLeft = (int)((s_rpCal.startUs + RP_CAL_DURATION_US > nowUs ?
                                     s_rpCal.startUs + RP_CAL_DURATION_US - nowUs : 0) / 1000000) + 1;
            int frames = s_rpCal.nFrames;
            RpCalib* copy = NULL;
            if (done) {
                s_rpCal.active = 0;
                copy = malloc(sizeof(RpCalib));
                if (copy != NULL) {
                    memcpy(copy, &s_rpCal, sizeof(RpCalib));
                }
            }
            pthread_mutex_unlock(&s_rpLock);
            
            if (!done) {
                return [NSString stringWithFormat:
                        @"AUTO-CALIBRATING  %d s\n"
                        @"Stand still and turn the camera with the right stick:\n"
                        @"left/right and up/down, slow and fast, with stops.\n"
                        @"(%d frames measured)", secondsLeft, frames];
            }
            
            // Decoding has stopped after this, so the HUD data is safe to copy
            [self calibrationTeardownSession];
            RpHudAccum* hudCopy = NULL;
            if (_rpCalCtx != NULL) {
                hudCopy = malloc(sizeof(RpHudAccum));
                if (hudCopy != NULL) {
                    memcpy(hudCopy, &_rpCalCtx->hud, sizeof(RpHudAccum));
                }
            }
            if (copy == NULL) {
                free(hudCopy);
                [self calibrationFail:@"Auto-calibrate: out of memory." link:link];
                return _rpCalMessage;
            }
            pthread_mutex_lock(&s_rpLock);
            RpConfig prevCfg = s_rpConfig;
            pthread_mutex_unlock(&s_rpLock);
            double windowMs = _rpLastWindowMs > 0 ? _rpLastWindowMs : 30.0;
            double freeX = _rpFreeX, freeY = _rpFreeY;
            
            // For the resolution tip: the video's size on screen in pixels
            CGFloat nativeScale = _view.window.windowScene.screen.nativeScale;
            if (nativeScale <= 0) nativeScale = 2.0;
            CGSize videoPx = CGSizeMake(displayLayer.bounds.size.width * nativeScale,
                                        displayLayer.bounds.size.height * nativeScale);
            int streamW = 0, streamH = 0;
            if (formatDesc != NULL) {
                CMVideoDimensions dims = CMVideoFormatDescriptionGetDimensions(formatDesc);
                streamW = dims.width;
                streamH = dims.height;
            }
            
            _rpCalState = RP_CAL_FITTING;
            dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
                RpCalFullResult* result = calloc(1, sizeof(RpCalFullResult));
                if (result != NULL) {
                    rp_cal_full(copy, hudCopy, &prevCfg, windowMs, freeX, freeY, result);
                }
                free(copy);
                free(hudCopy);
                dispatch_async(dispatch_get_main_queue(), ^{
                    NSString* message;
                    if (result == NULL) {
                        message = @"Auto-calibrate failed: out of memory.";
                    }
                    else {
                        RpConfig applied = prevCfg;
                        if (result->fit.ok) {
                            pthread_mutex_lock(&s_rpLock);
                            rp_cal_apply_full(result, &s_rpConfig);
                            applied = s_rpConfig;
                            s_rpMenu.dirty = 1;   // saved on the next refresh
                            pthread_mutex_unlock(&s_rpLock);
                        }
                        message = [NSString stringWithUTF8String:result->summary] ?: @"Auto-calibrate finished.";
                        if (!result->fit.ok) {
                            message = [@"Auto-calibrate failed: " stringByAppendingString:message];
                        }
                        else {
                            // Sharpness tip: cropping enlarges the picture, so stream at
                            // a higher resolution if the current one is below that
                            RpTransform t = rp_compute_transform(&applied, 0.0, 0.0, 1.0, 1.0);
                            double scale = rp_wide_fov_active(&applied) ? t.scale
                                         : 1.0 + 2.0 * rp_az_max_pct(&applied) / 100.0;
                            if (scale > 1.1 && streamW > 0 && videoPx.width > 0) {
                                int needW = (int)(ceil(videoPx.width * scale / 16.0) * 16.0);
                                int needH = (int)(ceil(videoPx.height * scale / 16.0) * 16.0);
                                if (streamW < needW * 0.9) {
                                    message = [message stringByAppendingFormat:
                                               @"\nTip: for full sharpness, stream at about %dx%d (now %dx%d)",
                                               needW, needH, streamW, streamH];
                                }
                            }
                        }
                        Log(LOG_I, @"Reprojection calibration:\n%@", message);
                        free(result);
                    }
                    self->_rpCalMessage = message;
                    self->_rpCalState = RP_CAL_RESULT;
                    self->_rpCalResultUntil = CACurrentMediaTime() + 14.0;   // long enough to read
                });
            });
            return @"AUTO-CALIBRATE: calculating...";
        }
            
        case RP_CAL_FITTING:
            return @"AUTO-CALIBRATE: calculating...";
            
        case RP_CAL_RESULT:
            if (CACurrentMediaTime() > _rpCalResultUntil) {
                _rpCalState = RP_CAL_IDLE;
                _rpCalMessage = nil;
                return nil;
            }
            return _rpCalMessage;
            
        default:
            return nil;
    }
}

#pragma mark - Reprojection

- (void)reprojectionLinkCallback:(CADisplayLink *)link
{
    [self updateReprojection:link];
}

- (void)updateReprojection:(CADisplayLink *)link
{
    if (displayLayer == nil) {
        return;
    }
    
    // When will this refresh reach the screen, on Moonlight's microsecond clock?
    uint64_t nowUs = LiGetMicroseconds();
    double aheadS = link.targetTimestamp - CACurrentMediaTime();
    if (!(aheadS > 0.0)) aheadS = 0.0;
    if (aheadS > 0.1) aheadS = 0.1;
    uint64_t displayUs = nowUs + (uint64_t)(aheadS * 1000000.0);
    
    uint32_t rttMs = 0;
    if (!LiGetEstimatedRttInfo(&rttMs, NULL)) {
        rttMs = 0;
    }
    
    // Free screen space around the video (e.g. black bars when the stream is
    // narrower than the iPhone screen): the picture can slide into it unzoomed
    {
        CGSize vs = displayLayer.bounds.size, ss = _view.bounds.size;
        _rpFreeX = (vs.width > 0 && ss.width > vs.width) ? (ss.width - vs.width) / 2.0 / vs.width : 0.0;
        _rpFreeY = (vs.height > 0 && ss.height > vs.height) ? (ss.height - vs.height) / 2.0 / vs.height : 0.0;
    }
    
    RpConfig cfg;
    RpConfig saveCfg;
    memset(&saveCfg, 0, sizeof(saveCfg));
    BOOL menuActive, needsSave = NO;
    NSString* profile;
    double windowMs = 0.0, yawDeg = 0.0, pitchDeg = 0.0;
    char menuText[1024];
    menuText[0] = 0;
    
    BOOL calRequested;
    pthread_mutex_lock(&s_rpLock);
    cfg = s_rpConfig;
    menuActive = s_rpMenu.active;
    profile = s_rpProfile;
    calRequested = s_rpMenu.calRequested;
    s_rpMenu.calRequested = 0;
    if (s_rpMenu.dirty) {
        s_rpMenu.dirty = 0;
        saveCfg = s_rpConfig;
        needsSave = YES;
    }
    if (cfg.enabled && !menuActive && _rpHaveFrame) {
        windowMs = rp_window_ms(displayUs, _rpFrameRecvUs, (double)rttMs, _rpFrameHostMs, cfg.latencyOffsetMs);
        _rpLastWindowMs = windowMs;
        uint64_t windowUs = (uint64_t)(windowMs * 1000.0);
        uint64_t startUs = displayUs > windowUs ? displayUs - windowUs : 0;
        rp_integrate(&s_rpHistory, &cfg, startUs, displayUs, &yawDeg, &pitchDeg);
        
        // Auto zoom: learn how much border this game needs; only glides while still.
        // Black bars beside the video (stream narrower than the screen) count as border.
        s_rpAutoZoom.freeX = _rpFreeX;
        s_rpAutoZoom.freeY = _rpFreeY;
        double dt = s_rpAutoZoomLast > 0 ? link.timestamp - s_rpAutoZoomLast : 0.0;
        if (dt > 0.0 && rp_az_step(&s_rpAutoZoom, &s_rpConfig, yawDeg, pitchDeg, dt) != RP_AZ_NONE) {
            cfg.marginPct = s_rpConfig.marginPct;
            // Persist the learned zoom once it has moved a noticeable amount
            if (fabsf(s_rpConfig.marginPct - s_rpAutoZoomSaved) >= 1.0f && !s_rpAutoZoom.moving) {
                s_rpAutoZoomSaved = s_rpConfig.marginPct;
                saveCfg = s_rpConfig;
                needsSave = YES;
            }
        }
    }
    if (link.timestamp > s_rpAutoZoomLast) {
        s_rpAutoZoomLast = link.timestamp;
    }
    if (menuActive) {
        rp_menu_format(&s_rpMenu, &cfg, profile.UTF8String, menuText, sizeof(menuText));
    }
    pthread_mutex_unlock(&s_rpLock);
    
    if (needsSave) {
        RpSaveProfile(&saveCfg, profile);
    }
    
    // Only run the full-rate link while it has something to do. The stream-rate
    // link keeps running and unpauses it when reprojection is turned back on.
    BOOL fastLinkWanted = cfg.enabled && !menuActive;
    if (_rpDisplayLink != nil && _rpDisplayLink.paused == fastLinkWanted) {
        _rpDisplayLink.paused = !fastLinkWanted;
    }
    
    // Apply the shift to the video layer (no implicit animation)
    CGAffineTransform xform = CGAffineTransformIdentity;
    RpTransform t = { 0.0, 0.0, 1.0 };
    if (cfg.enabled && !menuActive) {
        CGSize size = displayLayer.bounds.size;
        t = rp_compute_transform_ex(&cfg, yawDeg, pitchDeg, size.width, size.height, _rpFreeX, _rpFreeY);
        xform = CGAffineTransformMake(t.scale, 0, 0, t.scale, t.dx, t.dy);
    }
    s_rpDisplayScale = xform.a;
    if (!CGAffineTransformEqualToTransform(displayLayer.affineTransform, xform)) {
        [CATransaction begin];
        [CATransaction setDisableActions:YES];
        displayLayer.affineTransform = xform;
        [CATransaction commit];
    }
    
    // Overlay: menu always refreshes, debug stats ~10 times a second, and a
    // short hint at the start of each stream so the controls are discoverable
    if (_rpHintUntil == 0 && _rpHaveFrame) {
        _rpHintUntil = link.timestamp + 4.0;
    }
    NSString* calText = [self calibrationTick:link requested:calRequested hfov:cfg.hfovDeg];
    NSString* text = nil;
    if (menuActive) {
        text = [NSString stringWithUTF8String:menuText];
    }
    else if (calText != nil) {
        text = calText;
    }
    else if (!cfg.showDebug && link.timestamp < _rpHintUntil) {
        text = [NSString stringWithFormat:@"Reprojection %@ [%@]  -  L3+R3 for settings",
                cfg.enabled ? @"ON" : @"OFF", profile];
    }
    else if (cfg.showDebug) {
        if (link.timestamp - _rpLastDebugUpdate < 0.1 && _rpLabelText != nil) {
            return;
        }
        _rpLastDebugUpdate = link.timestamp;
        double sinceRecvMs = (_rpHaveFrame && displayUs > _rpFrameRecvUs) ? (displayUs - _rpFrameRecvUs) / 1000.0 : 0.0;
        text = [NSString stringWithFormat:
                @"REPROJECTION %@  (L3+R3: settings)\n"
                @"RTT %u ms  host %.1f ms  frame age %.1f ms  offset %+.0f ms\n"
                @"window %.1f ms  yaw %+.2f deg  pitch %+.2f deg\n"
                @"shift %+.0f, %+.0f pt  zoom %.2fx",
                cfg.enabled ? @"ON" : @"OFF",
                rttMs, _rpFrameHostMs, sinceRecvMs, cfg.latencyOffsetMs,
                windowMs, yawDeg, pitchDeg,
                t.dx, t.dy, t.scale];
    }
    [self setReprojectionOverlayText:text];
}

- (void)setReprojectionOverlayText:(NSString*)text
{
    if (text == nil) {
        if (_rpOverlay != nil && !_rpOverlay.hidden) {
            _rpOverlay.hidden = YES;
        }
        _rpLabelText = nil;
        return;
    }
    
    if (_rpOverlay == nil) {
        _rpOverlay = [[UIView alloc] init];
        _rpOverlay.backgroundColor = [UIColor colorWithWhite:0.0 alpha:0.75];
        _rpOverlay.userInteractionEnabled = NO;
        _rpOverlay.layer.cornerRadius = 8;
        _rpOverlay.clipsToBounds = YES;
        
        _rpLabel = [[UILabel alloc] init];
        _rpLabel.numberOfLines = 0;
        _rpLabel.font = [UIFont monospacedSystemFontOfSize:12 weight:UIFontWeightMedium];
        _rpLabel.textColor = [UIColor whiteColor];
        _rpLabel.textAlignment = NSTextAlignmentLeft;
        [_rpOverlay addSubview:_rpLabel];
        [_view addSubview:_rpOverlay];
    }
    
    if (![text isEqualToString:_rpLabelText]) {
        _rpLabelText = text;
        _rpLabel.text = text;
        
        const CGFloat pad = 8;
        UIEdgeInsets safe = _view.safeAreaInsets;
        CGFloat maxWidth = MAX(_view.bounds.size.width - safe.left - safe.right - 24 - 2 * pad, 100);
        CGSize fit = [_rpLabel sizeThatFits:CGSizeMake(maxWidth, CGFLOAT_MAX)];
        fit.width = MIN(ceil(fit.width), maxWidth);
        fit.height = ceil(fit.height);
        _rpLabel.frame = CGRectMake(pad, pad, fit.width, fit.height);
        _rpOverlay.frame = CGRectMake(safe.left + 12, safe.top + 12, fit.width + 2 * pad, fit.height + 2 * pad);
    }
    
    // Keep the overlay visible and on top of anything added after it
    if (_rpOverlay.hidden) {
        _rpOverlay.hidden = NO;
    }
    if (_view.subviews.lastObject != _rpOverlay) {
        [_view bringSubviewToFront:_rpOverlay];
    }
}

- (void)stop
{
    // Invalidate the display link on the main thread where it is created and fires.
    // This also ensures no callback can run after we return. LiStopConnection() is
    // always called on a background queue, so the main thread is never waiting on us.
    if ([NSThread isMainThread]) {
        [_displayLink invalidate];
        [_rpDisplayLink invalidate];
        [self calibrationTeardownSession];
        [self calibrationEndRecording];
    }
    else {
        dispatch_sync(dispatch_get_main_queue(), ^{
            [self->_displayLink invalidate];
            [self->_rpDisplayLink invalidate];
            [self calibrationTeardownSession];
            [self calibrationEndRecording];
        });
    }
}

#define NALU_START_PREFIX_SIZE 3
#define NAL_LENGTH_PREFIX_SIZE 4

- (void)updateAnnexBBufferForRange:(CMBlockBufferRef)frameBuffer dataBlock:(CMBlockBufferRef)dataBuffer offset:(int)offset length:(int)nalLength
{
    OSStatus status;
    size_t oldOffset = CMBlockBufferGetDataLength(frameBuffer);
    
    // Append a 4 byte buffer to the frame block for the length prefix
    status = CMBlockBufferAppendMemoryBlock(frameBuffer, NULL,
                                            NAL_LENGTH_PREFIX_SIZE,
                                            kCFAllocatorDefault, NULL, 0,
                                            NAL_LENGTH_PREFIX_SIZE, 0);
    if (status != noErr) {
        Log(LOG_E, @"CMBlockBufferAppendMemoryBlock failed: %d", (int)status);
        return;
    }
    
    // Write the length prefix to the new buffer
    const int dataLength = nalLength - NALU_START_PREFIX_SIZE;
    const uint8_t lengthBytes[] = {(uint8_t)(dataLength >> 24), (uint8_t)(dataLength >> 16),
        (uint8_t)(dataLength >> 8), (uint8_t)dataLength};
    status = CMBlockBufferReplaceDataBytes(lengthBytes, frameBuffer,
                                           oldOffset, NAL_LENGTH_PREFIX_SIZE);
    if (status != noErr) {
        Log(LOG_E, @"CMBlockBufferReplaceDataBytes failed: %d", (int)status);
        return;
    }
    
    // Attach the data buffer to the frame buffer by reference
    status = CMBlockBufferAppendBufferReference(frameBuffer, dataBuffer, offset + NALU_START_PREFIX_SIZE, dataLength, 0);
    if (status != noErr) {
        Log(LOG_E, @"CMBlockBufferAppendBufferReference failed: %d", (int)status);
        return;
    }
}

- (NSData*)getAv1CodecConfigurationBox:(NSData*)frameData  {
    AVIOContext* ioctx = NULL;
    int err;
    
    err = avio_open_dyn_buf(&ioctx);
    if (err < 0) {
        Log(LOG_E, @"avio_open_dyn_buf() failed: %d", err);
        return nil;
    }

    // Submit the IDR frame to write the av1C blob
    err = ff_isom_write_av1c(ioctx, (uint8_t*)frameData.bytes, (int)frameData.length, 1);
    if (err < 0) {
        Log(LOG_E, @"ff_isom_write_av1c() failed: %d", err);
        // Fall-through to close and free buffer
    }
    
    // Close the dynbuf and get the underlying buffer back (which we must free)
    uint8_t* av1cBuf = NULL;
    int av1cBufLen = avio_close_dyn_buf(ioctx, &av1cBuf);
    
    Log(LOG_I, @"av1C block is %d bytes", av1cBufLen);
    
    // Only return data if ff_isom_write_av1c() was successful
    NSData* data = nil;
    if (err >= 0 && av1cBufLen > 0) {
        data = [NSData dataWithBytes:av1cBuf length:av1cBufLen];
    }
    else {
        data = nil;
    }
    
    av_free(av1cBuf);
    return data;
}

// Much of this logic comes from Chrome
- (CMVideoFormatDescriptionRef)createAV1FormatDescriptionForIDRFrame:(NSData*)frameData {
    NSMutableDictionary* extensions = [[NSMutableDictionary alloc] init];

    CodedBitstreamContext* cbsCtx = NULL;
    int err = ff_cbs_init(&cbsCtx, AV_CODEC_ID_AV1, NULL);
    if (err < 0) {
        Log(LOG_E, @"ff_cbs_init() failed: %d", err);
        return nil;
    }
    
    AVPacket avPacket = {};
    avPacket.data = (uint8_t*)frameData.bytes;
    avPacket.size = (int)frameData.length;
    
    // Read the sequence header OBU
    CodedBitstreamFragment cbsFrag = {};
    err = ff_cbs_read_packet(cbsCtx, &cbsFrag, &avPacket);
    if (err < 0) {
        Log(LOG_E, @"ff_cbs_read_packet() failed: %d", err);
        ff_cbs_close(&cbsCtx);
        return nil;
    }
    
#define SET_CFSTR_EXTENSION(key, value) extensions[(__bridge NSString*)key] = (__bridge NSString*)(value)
#define SET_EXTENSION(key, value) extensions[(__bridge NSString*)key] = (value)

    SET_EXTENSION(kCMFormatDescriptionExtension_FormatName, @"av01");
    
    // We use the value for YUV without alpha, same as Chrome
    // https://developer.apple.com/library/archive/qa/qa1183/_index.html
    SET_EXTENSION(kCMFormatDescriptionExtension_Depth, @24);
    
    CodedBitstreamAV1Context* bitstreamCtx = (CodedBitstreamAV1Context*)cbsCtx->priv_data;
    AV1RawSequenceHeader* seqHeader = bitstreamCtx->sequence_header;
    if (seqHeader == NULL) {
        Log(LOG_E, @"AV1 sequence header not found in IDR frame!");
        ff_cbs_fragment_free(&cbsFrag);
        ff_cbs_close(&cbsCtx);
        return nil;
    }
    
    switch (seqHeader->color_config.color_primaries) {
        case 1: // CP_BT_709
            SET_CFSTR_EXTENSION(kCMFormatDescriptionExtension_ColorPrimaries,
                                kCMFormatDescriptionColorPrimaries_ITU_R_709_2);
            break;
            
        case 6: // CP_BT_601
            SET_CFSTR_EXTENSION(kCMFormatDescriptionExtension_ColorPrimaries,
                                kCMFormatDescriptionColorPrimaries_SMPTE_C);
            break;
            
        case 9: // CP_BT_2020
            SET_CFSTR_EXTENSION(kCMFormatDescriptionExtension_ColorPrimaries,
                                kCMFormatDescriptionColorPrimaries_ITU_R_2020);
            break;
            
        default:
            Log(LOG_W, @"Unsupported color_primaries value: %d", seqHeader->color_config.color_primaries);
            break;
    }
    
    switch (seqHeader->color_config.transfer_characteristics) {
        case 1: // TC_BT_709
        case 6: // TC_BT_601
            SET_CFSTR_EXTENSION(kCMFormatDescriptionExtension_TransferFunction,
                                kCMFormatDescriptionTransferFunction_ITU_R_709_2);
            break;
            
        case 7: // TC_SMPTE_240
            SET_CFSTR_EXTENSION(kCMFormatDescriptionExtension_TransferFunction,
                                kCMFormatDescriptionTransferFunction_SMPTE_240M_1995);
            break;
            
        case 8: // TC_LINEAR
            SET_CFSTR_EXTENSION(kCMFormatDescriptionExtension_TransferFunction,
                                kCMFormatDescriptionTransferFunction_Linear);
            break;
            
        case 14: // TC_BT_2020_10_BIT
        case 15: // TC_BT_2020_12_BIT
            SET_CFSTR_EXTENSION(kCMFormatDescriptionExtension_TransferFunction,
                                kCMFormatDescriptionTransferFunction_ITU_R_2020);
            break;
            
        case 16: // TC_SMPTE_2084
            SET_CFSTR_EXTENSION(kCMFormatDescriptionExtension_TransferFunction,
                                kCMFormatDescriptionTransferFunction_SMPTE_ST_2084_PQ);
            break;
            
        case 17: // TC_HLG
            SET_CFSTR_EXTENSION(kCMFormatDescriptionExtension_TransferFunction,
                                kCMFormatDescriptionTransferFunction_ITU_R_2100_HLG);
            break;
            
        default:
            Log(LOG_W, @"Unsupported transfer_characteristics value: %d", seqHeader->color_config.transfer_characteristics);
            break;
    }
    
    switch (seqHeader->color_config.matrix_coefficients) {
        case 1: // MC_BT_709
            SET_CFSTR_EXTENSION(kCMFormatDescriptionExtension_YCbCrMatrix,
                                kCMFormatDescriptionYCbCrMatrix_ITU_R_709_2);
            break;
            
        case 6: // MC_BT_601
            SET_CFSTR_EXTENSION(kCMFormatDescriptionExtension_YCbCrMatrix,
                                kCMFormatDescriptionYCbCrMatrix_ITU_R_601_4);
            break;
            
        case 7: // MC_SMPTE_240
            SET_CFSTR_EXTENSION(kCMFormatDescriptionExtension_YCbCrMatrix,
                                kCMFormatDescriptionYCbCrMatrix_SMPTE_240M_1995);
            break;
            
        case 9: // MC_BT_2020_NCL
            SET_CFSTR_EXTENSION(kCMFormatDescriptionExtension_YCbCrMatrix,
                                kCMFormatDescriptionYCbCrMatrix_ITU_R_2020);
            break;
            
        default:
            Log(LOG_W, @"Unsupported matrix_coefficients value: %d", seqHeader->color_config.matrix_coefficients);
            break;
    }
    
    SET_EXTENSION(kCMFormatDescriptionExtension_FullRangeVideo, @(seqHeader->color_config.color_range == 1));
    
    // Progressive content
    SET_EXTENSION(kCMFormatDescriptionExtension_FieldCount, @(1));
    
    switch (seqHeader->color_config.chroma_sample_position) {
        case 1: // CSP_VERTICAL
            SET_CFSTR_EXTENSION(kCMFormatDescriptionExtension_ChromaLocationTopField,
                                kCMFormatDescriptionChromaLocation_Left);
            break;
            
        case 2: // CSP_COLOCATED
            SET_CFSTR_EXTENSION(kCMFormatDescriptionExtension_ChromaLocationTopField,
                                kCMFormatDescriptionChromaLocation_TopLeft);
            break;
            
        default:
            Log(LOG_W, @"Unsupported chroma_sample_position value: %d", seqHeader->color_config.chroma_sample_position);
            break;
    }
    
    if (contentLightLevelInfo) {
        SET_EXTENSION(kCMFormatDescriptionExtension_ContentLightLevelInfo, contentLightLevelInfo);
    }
    
    if (masteringDisplayColorVolume) {
        SET_EXTENSION(kCMFormatDescriptionExtension_MasteringDisplayColorVolume, masteringDisplayColorVolume);
    }
    
    // Referenced the VP9 code in Chrome that performs a similar function
    // https://source.chromium.org/chromium/chromium/src/+/main:media/gpu/mac/vt_config_util.mm;drc=977dc02c431b4979e34c7792bc3d646f649dacb4;l=155
    extensions[(__bridge NSString*)kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms] =
    @{
        @"av1C" : [self getAv1CodecConfigurationBox:frameData],
    };
    extensions[@"BitsPerComponent"] = @(bitstreamCtx->bit_depth);
    
#undef SET_EXTENSION
#undef SET_CFSTR_EXTENSION
    
    // AV1 doesn't have a special format description function like H.264 and HEVC have, so we just use the generic one
    CMVideoFormatDescriptionRef formatDesc = NULL;
    OSStatus status = CMVideoFormatDescriptionCreate(kCFAllocatorDefault, kCMVideoCodecType_AV1,
                                                     bitstreamCtx->frame_width, bitstreamCtx->frame_height,
                                                     (__bridge CFDictionaryRef)extensions,
                                                     &formatDesc);
    if (status != noErr) {
        Log(LOG_E, @"Failed to create AV1 format description: %d", (int)status);
        formatDesc = NULL;
    }
    
    ff_cbs_fragment_free(&cbsFrag);
    ff_cbs_close(&cbsCtx);
    return formatDesc;
}

// This function must free data for bufferType == BUFFER_TYPE_PICDATA
- (int)submitDecodeBuffer:(unsigned char *)data length:(int)length bufferType:(int)bufferType decodeUnit:(PDECODE_UNIT)du
{
    OSStatus status;
    
    // Construct a new format description object each time we receive an IDR frame
    if (du->frameType == FRAME_TYPE_IDR) {
        if (bufferType != BUFFER_TYPE_PICDATA) {
            if (bufferType == BUFFER_TYPE_VPS || bufferType == BUFFER_TYPE_SPS || bufferType == BUFFER_TYPE_PPS) {
                // Add new parameter set into the parameter set array
                int startLen = data[2] == 0x01 ? 3 : 4;
                [parameterSetBuffers addObject:[NSData dataWithBytes:&data[startLen] length:length - startLen]];
            }
            
            // Data is NOT to be freed here. It's a direct usage of the caller's buffer.
            
            // No frame data to submit for these NALUs
            return DR_OK;
        }
        
        // Create the new format description when we get the first picture data buffer of an IDR frame.
        // This is the only way we know that there is no more CSD for this frame.
        //
        // NB: This logic depends on the fact that we submit all picture data in one buffer!
        
        // Free the old format description
        if (formatDesc != NULL) {
            CFRelease(formatDesc);
            formatDesc = NULL;
        }
        
        if (videoFormat & VIDEO_FORMAT_MASK_H264) {
            // Construct parameter set arrays for the format description
            size_t parameterSetCount = [parameterSetBuffers count];
            const uint8_t* parameterSetPointers[parameterSetCount];
            size_t parameterSetSizes[parameterSetCount];
            for (int i = 0; i < parameterSetCount; i++) {
                NSData* parameterSet = parameterSetBuffers[i];
                parameterSetPointers[i] = parameterSet.bytes;
                parameterSetSizes[i] = parameterSet.length;
            }
            
            Log(LOG_I, @"Constructing new H264 format description");
            status = CMVideoFormatDescriptionCreateFromH264ParameterSets(kCFAllocatorDefault,
                                                                         parameterSetCount,
                                                                         parameterSetPointers,
                                                                         parameterSetSizes,
                                                                         NAL_LENGTH_PREFIX_SIZE,
                                                                         &formatDesc);
            if (status != noErr) {
                Log(LOG_E, @"Failed to create H264 format description: %d", (int)status);
                formatDesc = NULL;
            }
            
            // Free parameter set buffers after submission
            [parameterSetBuffers removeAllObjects];
        }
        else if (videoFormat & VIDEO_FORMAT_MASK_H265) {
            // Construct parameter set arrays for the format description
            size_t parameterSetCount = [parameterSetBuffers count];
            const uint8_t* parameterSetPointers[parameterSetCount];
            size_t parameterSetSizes[parameterSetCount];
            for (int i = 0; i < parameterSetCount; i++) {
                NSData* parameterSet = parameterSetBuffers[i];
                parameterSetPointers[i] = parameterSet.bytes;
                parameterSetSizes[i] = parameterSet.length;
            }
            
            Log(LOG_I, @"Constructing new HEVC format description");
            
            NSMutableDictionary* videoFormatParams = [[NSMutableDictionary alloc] init];
            
            if (contentLightLevelInfo) {
                [videoFormatParams setObject:contentLightLevelInfo forKey:(__bridge NSString*)kCMFormatDescriptionExtension_ContentLightLevelInfo];
            }
            
            if (masteringDisplayColorVolume) {
                [videoFormatParams setObject:masteringDisplayColorVolume forKey:(__bridge NSString*)kCMFormatDescriptionExtension_MasteringDisplayColorVolume];
            }
            
            status = CMVideoFormatDescriptionCreateFromHEVCParameterSets(kCFAllocatorDefault,
                                                                         parameterSetCount,
                                                                         parameterSetPointers,
                                                                         parameterSetSizes,
                                                                         NAL_LENGTH_PREFIX_SIZE,
                                                                         (__bridge CFDictionaryRef)videoFormatParams,
                                                                         &formatDesc);
            
            if (status != noErr) {
                Log(LOG_E, @"Failed to create HEVC format description: %d", (int)status);
                formatDesc = NULL;
            }
            
            // Free parameter set buffers after submission
            [parameterSetBuffers removeAllObjects];
        }
        else if (videoFormat & VIDEO_FORMAT_MASK_AV1) {
            NSData* fullFrameData = [NSData dataWithBytesNoCopy:data length:length freeWhenDone:NO];
            
            Log(LOG_I, @"Constructing new AV1 format description");
            formatDesc = [self createAV1FormatDescriptionForIDRFrame:fullFrameData];
        }
        else {
            // Unsupported codec!
            abort();
        }
    }
    
    if (formatDesc == NULL) {
        // Can't decode if we haven't gotten our parameter sets yet
        free(data);
        return DR_NEED_IDR;
    }
    
    // Check for previous decoder errors before doing anything
    if (displayLayer.status == AVQueuedSampleBufferRenderingStatusFailed) {
        Log(LOG_E, @"Display layer rendering failed: %@", displayLayer.error);
        
        // Recreate the display layer. We are already on the main thread,
        // so this is safe to do right here.
        [self reinitializeDisplayLayer];
        
        // Request an IDR frame to initialize the new decoder
        free(data);
        return DR_NEED_IDR;
    }
    
    // Now we're decoding actual frame data here
    CMBlockBufferRef frameBlockBuffer;
    CMBlockBufferRef dataBlockBuffer;
    
    status = CMBlockBufferCreateWithMemoryBlock(NULL, data, length, kCFAllocatorDefault, NULL, 0, length, 0, &dataBlockBuffer);
    if (status != noErr) {
        Log(LOG_E, @"CMBlockBufferCreateWithMemoryBlock failed: %d", (int)status);
        free(data);
        return DR_NEED_IDR;
    }
    
    // From now on, CMBlockBuffer owns the data pointer and will free it when it's dereferenced
    
    status = CMBlockBufferCreateEmpty(NULL, 0, 0, &frameBlockBuffer);
    if (status != noErr) {
        Log(LOG_E, @"CMBlockBufferCreateEmpty failed: %d", (int)status);
        CFRelease(dataBlockBuffer);
        return DR_NEED_IDR;
    }
    
    // H.264 and HEVC formats require NAL prefix fixups from Annex B to length-delimited
    if (videoFormat & (VIDEO_FORMAT_MASK_H264 | VIDEO_FORMAT_MASK_H265)) {
        int lastOffset = -1;
        for (int i = 0; i < length - NALU_START_PREFIX_SIZE; i++) {
            // Search for a NALU
            if (data[i] == 0 && data[i+1] == 0 && data[i+2] == 1) {
                // It's the start of a new NALU
                if (lastOffset != -1) {
                    // We've seen a start before this so enqueue that NALU
                    [self updateAnnexBBufferForRange:frameBlockBuffer dataBlock:dataBlockBuffer offset:lastOffset length:i - lastOffset];
                }
                
                lastOffset = i;
            }
        }
        
        if (lastOffset != -1) {
            // Enqueue the remaining data
            [self updateAnnexBBufferForRange:frameBlockBuffer dataBlock:dataBlockBuffer offset:lastOffset length:length - lastOffset];
        }
    }
    else {
        // For formats that require no length-changing fixups, just append a reference to the raw data block
        status = CMBlockBufferAppendBufferReference(frameBlockBuffer, dataBlockBuffer, 0, length, 0);
        if (status != noErr) {
            Log(LOG_E, @"CMBlockBufferAppendBufferReference failed: %d", (int)status);
            return DR_NEED_IDR;
        }
    }
        
    CMSampleBufferRef sampleBuffer;
    
    CMSampleTimingInfo sampleTiming = {kCMTimeInvalid, CMTimeMake(du->presentationTimeUs, 1000000), kCMTimeInvalid};
    
    status = CMSampleBufferCreateReady(kCFAllocatorDefault,
                                  frameBlockBuffer,
                                  formatDesc, 1, 1,
                                  &sampleTiming, 0, NULL,
                                  &sampleBuffer);
    if (status != noErr) {
        Log(LOG_E, @"CMSampleBufferCreate failed: %d", (int)status);
        CFRelease(dataBlockBuffer);
        CFRelease(frameBlockBuffer);
        return DR_NEED_IDR;
    }

    // Enqueue the next frame
    [self->displayLayer enqueueSampleBuffer:sampleBuffer];
    
    // Remember when this frame arrived so reprojection knows how stale it is
    self->_rpHaveFrame = YES;
    rp_clock_update(&self->_rpClock, du->receiveTimeUs, du->presentationTimeUs);
    self->_rpFrameRecvUs = rp_clock_typical_recv(&self->_rpClock, du->receiveTimeUs, du->presentationTimeUs);
    if (du->frameHostProcessingLatency != 0) {
        // Zero means "not provided" or a repeated frame: keep the last value.
        // Averaged, to pair with the typical arrival time above.
        double hostMs = du->frameHostProcessingLatency / 10.0;
        self->_rpFrameHostMs = self->_rpFrameHostMs <= 0.0 ? hostMs
                             : self->_rpFrameHostMs + 0.05 * (hostMs - self->_rpFrameHostMs);
    }
    
    // Auto-calibration: decode a copy of the frame to measure how the picture moved
    if (self->_rpCalState == RP_CAL_WAIT_IDR || self->_rpCalState == RP_CAL_RECORDING) {
        [self calibrationSubmitSample:sampleBuffer isIdr:(du->frameType == FRAME_TYPE_IDR)];
    }
    
    if (du->frameType == FRAME_TYPE_IDR) {
        // Ensure the layer is visible now
        self->displayLayer.hidden = NO;
        
        // Tell our parent VC to hide the progress indicator
        [self->_callbacks videoContentShown];
    }
    
    // Dereference the buffers
    CFRelease(dataBlockBuffer);
    CFRelease(frameBlockBuffer);
    CFRelease(sampleBuffer);
    
    return DR_OK;
}

- (void)setHdrMode:(BOOL)enabled {
    SS_HDR_METADATA hdrMetadata;
    
    BOOL hasMetadata = enabled && LiGetHdrMetadata(&hdrMetadata);
    BOOL metadataChanged = NO;
    
    if (hasMetadata && hdrMetadata.displayPrimaries[0].x != 0 && hdrMetadata.maxDisplayLuminance != 0) {
        // This data is all in big-endian
        struct {
          vector_ushort2 primaries[3];
          vector_ushort2 white_point;
          uint32_t luminance_max;
          uint32_t luminance_min;
        } __attribute__((packed, aligned(4))) mdcv;

        // mdcv is in GBR order while SS_HDR_METADATA is in RGB order
        mdcv.primaries[0].x = __builtin_bswap16(hdrMetadata.displayPrimaries[1].x);
        mdcv.primaries[0].y = __builtin_bswap16(hdrMetadata.displayPrimaries[1].y);
        mdcv.primaries[1].x = __builtin_bswap16(hdrMetadata.displayPrimaries[2].x);
        mdcv.primaries[1].y = __builtin_bswap16(hdrMetadata.displayPrimaries[2].y);
        mdcv.primaries[2].x = __builtin_bswap16(hdrMetadata.displayPrimaries[0].x);
        mdcv.primaries[2].y = __builtin_bswap16(hdrMetadata.displayPrimaries[0].y);

        mdcv.white_point.x = __builtin_bswap16(hdrMetadata.whitePoint.x);
        mdcv.white_point.y = __builtin_bswap16(hdrMetadata.whitePoint.y);

        // These luminance values are in 10000ths of a nit
        mdcv.luminance_max = __builtin_bswap32((uint32_t)hdrMetadata.maxDisplayLuminance * 10000);
        mdcv.luminance_min = __builtin_bswap32(hdrMetadata.minDisplayLuminance);

        NSData* newMdcv = [NSData dataWithBytes:&mdcv length:sizeof(mdcv)];
        if (masteringDisplayColorVolume == nil || ![newMdcv isEqualToData:masteringDisplayColorVolume]) {
            masteringDisplayColorVolume = newMdcv;
            metadataChanged = YES;
        }
    }
    else if (masteringDisplayColorVolume != nil) {
        masteringDisplayColorVolume = nil;
        metadataChanged = YES;
    }
    
    if (hasMetadata && hdrMetadata.maxContentLightLevel != 0 && hdrMetadata.maxFrameAverageLightLevel != 0) {
        // This data is all in big-endian
        struct {
            uint16_t max_content_light_level;
            uint16_t max_frame_average_light_level;
        } __attribute__((packed, aligned(2))) cll;

        cll.max_content_light_level = __builtin_bswap16(hdrMetadata.maxContentLightLevel);
        cll.max_frame_average_light_level = __builtin_bswap16(hdrMetadata.maxFrameAverageLightLevel);

        NSData* newCll = [NSData dataWithBytes:&cll length:sizeof(cll)];
        if (contentLightLevelInfo == nil || ![newCll isEqualToData:contentLightLevelInfo]) {
            contentLightLevelInfo = newCll;
            metadataChanged = YES;
        }
    }
    else if (contentLightLevelInfo != nil) {
        contentLightLevelInfo = nil;
        metadataChanged = YES;
    }
    
    // If the metadata changed, request an IDR frame to re-create the CMVideoFormatDescription
    if (metadataChanged) {
        LiRequestIdrFrame();
    }
}

@end
