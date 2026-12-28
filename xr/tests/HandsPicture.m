// SPDX-License-Identifier: BSD-2-Clause-Patent
// The hand models of AxrpuckMove.metal over made-up layers with depth: a keyboard at 0.5 m, a hand at 0.4 m typing on it, and a plate at 0.3 m
// that hides the little finger's side. On a Mac: HandsPicture AxrpuckMove.metal [FILE.ppm]. The fingertip pokes 1 cm through the keyboard.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include "../AxrpuckHands.h"
enum {W = 1920, H = 1200, STEP = 4};
static const float kSide = 0.0315f, kTangents[4] = {0.75f, 0.75f, 0.47f, 0.47f}, kNear = 0.1f;
#define CHECK(x) do if (!(x)) {fprintf(stderr, "HandsPicture line %d: %s\n", __LINE__, #x); return 1;} while (0)
int main(int argc, char **argv) {@autoreleasepool {
    axrpuck_hand_model_t hand = {.tracked = 1};
    const float palm[3] = {0.03f, -0.10f, -0.36f};
    for (int j = 0; j < AXRPUCK_HANDS_JOINTS; j++) {
        float *const p = hand.joint[j];
        if (j < 2) {p[0] = palm[0]; p[1] = palm[1] + (j ? -0.06f : 0); p[2] = palm[2] + (j ? 0.02f : 0); p[3] = j ? 0.02f : 0.012f; continue;}
        if (j < 6) {const float k = (float)(j - 2) / 3; p[0] = palm[0] - 0.025f - 0.04f * k; p[1] = palm[1] - 0.035f + 0.07f * k; p[2] = palm[2] - 0.05f * k; p[3] = 0.012f - 0.003f * k; continue;}
        const int f = (j - 6) / 5; const float k = (float)((j - 6) % 5) / 4;
        p[0] = palm[0] + (0.022f * f - 0.03f) * (0.7f + 0.3f * k); p[1] = palm[1] - 0.03f + 0.15f * k; p[2] = palm[2] - (f ? 0.10f : 0.15f) * k * k; p[3] = 0.011f - 0.004f * k;
    }
    const axrpuck_view view = {{0, 0, 0, 1}, {0, 0, 0}};
    axrpuck_hand_seen seen;
    // Behind the head, far beside it, or not a number: not drawn.
    axrpuck_hand_model_t bad = hand;
    for (int j = 0; j < AXRPUCK_HANDS_JOINTS; j++) bad.joint[j][2] = 0.4f;
    CHECK(!axrpuck_hand_look(&bad, false, &view, kSide, kTangents, W, 1, &seen));
    for (int j = 0; j < AXRPUCK_HANDS_JOINTS; j++) {bad.joint[j][2] = -0.4f; bad.joint[j][0] = 3;}
    CHECK(!axrpuck_hand_look(&bad, false, &view, kSide, kTangents, W, 1, &seen));
    bad = hand; bad.joint[9][1] = NAN; bad.joint[9][2] = NAN;
    CHECK(!axrpuck_hand_look(&bad, false, &view, kSide, kTangents, W, 1, &seen));
    // The same from a head that is elsewhere and turned, with the hand along.
    axrpuck_view turned = {{0, sinf(0.4f), 0, cosf(0.4f)}, {1, 2, 3}};
    axrpuck_hand_model_t along = hand; axrpuck_hand_seen again;
    float m[3][3]; axrpuck_view_matrix(turned.q, m);
    for (int j = 0; j < AXRPUCK_HANDS_JOINTS; j++) for (int i = 0; i < 3; i++) along.joint[j][i] = turned.p[i] + m[i][0] * hand.joint[j][0] + m[i][1] * hand.joint[j][1] + m[i][2] * hand.joint[j][2];
    const uint32_t cells = axrpuck_hand_look(&hand, false, &view, kSide, kTangents, W, 1, &seen);
    CHECK(cells && axrpuck_hand_look(&along, false, &turned, kSide, kTangents, W, 1, &again));
    for (size_t i = 0; i < offsetof(axrpuck_hand_seen, cell) / 4; i++) CHECK(fabsf(((float *)&seen)[i] - ((float *)&again)[i]) < 1e-4f);

    uint8_t *picture = calloc(W * H, 4), *got = malloc(W * H * 4); float *z = calloc(W * H, 4);
    for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {
        const float rx = (x + 0.5f) / W * 1.5f - 0.75f, ry = 0.47f - (y + 0.5f) / H * 0.94f;
        const float kx = kSide + rx * 0.5f, ky = ry * 0.5f, px = kSide + rx * 0.3f, py = ry * 0.3f;
        uint8_t *const c = picture + 4 * (y * W + x);
        if (px > 0.045f && px < 0.09f && py > -0.12f && py < 0.05f) {c[0] = 40; c[1] = 90; c[2] = 200; c[3] = 255; z[y * W + x] = kNear / 0.3f;}
        else if (fabsf(kx) < 0.2f && fabsf(ky + 0.02f) < 0.1f) {
            const bool key = fmodf(kx + 1, 0.03f) > 0.004f && fmodf(ky + 1, 0.03f) > 0.004f;
            c[0] = c[1] = c[2] = key ? 235 : 60; c[3] = 255; z[y * W + x] = kNear / 0.5f;
        }
    }
    id<MTLDevice> device = MTLCreateSystemDefaultDevice(); NSError *error = nil;
    id<MTLLibrary> library = [device newLibraryWithSource:[NSString stringWithContentsOfFile:@(argv[1]) encoding:NSUTF8StringEncoding error:nil] options:nil error:&error];
    if (!library) {NSLog(@"%@", error); return 2;}
    id<MTLTexture> (^make)(MTLPixelFormat, bool, MTLTextureUsage) = ^(MTLPixelFormat f, bool array, MTLTextureUsage u) {
        MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:f width:W height:H mipmapped:NO];
        if (array) {d.textureType = MTLTextureType2DArray; d.arrayLength = 2;}
        d.usage = u; d.storageMode = MTLStorageModeShared; return [device newTextureWithDescriptor:d];};
    const MTLRegion all = MTLRegionMake2D(0, 0, W, H);
    id<MTLTexture> colour = make(MTLPixelFormatRGBA8Unorm_sRGB, true, MTLTextureUsageShaderRead), deep = make(MTLPixelFormatDepth32Float, true, MTLTextureUsageShaderRead);
    id<MTLTexture> little = make(MTLPixelFormatR32Float, false, MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite), to = make(MTLPixelFormatRGBA8Unorm_sRGB, false, MTLTextureUsageRenderTarget);
    [colour replaceRegion:all mipmapLevel:0 slice:0 withBytes:picture bytesPerRow:W * 4 bytesPerImage:0];
    for (int i = 0; i < 2; i++) [deep replaceRegion:all mipmapLevel:0 slice:i withBytes:z bytesPerRow:W * 4 bytesPerImage:0];
    axrpuck_moves moves = {.how = {0, 1}}; axrpuck_layer *const l = &moves.layer[0];
    axrpuck_layer_move(&view, &view, kSide, kTangents, 0, l);
    l->at[0][3] = 1; l->at[1][3] = 1; l->at[2][3] = 0; l->depth[1] = kNear; l->depth[2] = 1; l->guess[0] = 1; l->guess[1] = 2; l->guess[2] = W / STEP; l->guess[3] = H / STEP;
    id<MTLRenderPipelineState> state[3];     // the last one for recordings: black lets the room through
    for (int k = 0; k < 3; k++) {
        MTLRenderPipelineDescriptor *d = [MTLRenderPipelineDescriptor new];
        d.vertexFunction = [library newFunctionWithName:k ? @"hands_vertex" : @"move_vertex"]; d.fragmentFunction = [library newFunctionWithName:k ? @"hands_fragment" : @"move_1"];
        MTLRenderPipelineColorAttachmentDescriptor *c = d.colorAttachments[0]; c.pixelFormat = to.pixelFormat; c.blendingEnabled = k > 0;
        c.sourceRGBBlendFactor = c.sourceAlphaBlendFactor = MTLBlendFactorOne; c.destinationRGBBlendFactor = c.destinationAlphaBlendFactor = MTLBlendFactorOneMinusSourceAlpha;
        if (k == 2) c.sourceAlphaBlendFactor = MTLBlendFactorZero;
        if (!(state[k] = [device newRenderPipelineStateWithDescriptor:d error:&error])) {NSLog(@"%@", error); return 2;}
    }
    id<MTLCommandBuffer> buffer = [[device newCommandQueue] commandBuffer];
    id<MTLComputeCommandEncoder> c = [buffer computeCommandEncoder]; const uint32_t rows = H / STEP;
    [c setTexture:deep atIndex:0]; [c setTexture:little atIndex:1]; [c setBytes:&rows length:4 atIndex:0];
    [c setComputePipelineState:[device newComputePipelineStateWithFunction:[library newFunctionWithName:@"depth_small"] error:nil]];
    [c dispatchThreads:MTLSizeMake(W / STEP, H / STEP, 2) threadsPerThreadgroup:MTLSizeMake(8, 8, 1)]; [c endEncoding];
    MTLRenderPassDescriptor *pass = [MTLRenderPassDescriptor renderPassDescriptor]; pass.colorAttachments[0].texture = to;
    pass.colorAttachments[0].loadAction = MTLLoadActionClear; pass.colorAttachments[0].storeAction = MTLStoreActionStore;
    id<MTLRenderCommandEncoder> e = [buffer renderCommandEncoderWithDescriptor:pass];
    [e setFragmentBytes:&moves length:sizeof moves atIndex:0]; [e setFragmentTexture:colour atIndex:0]; [e setFragmentTexture:little atIndex:5];
    [e setRenderPipelineState:state[0]]; [e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [e setRenderPipelineState:state[1]]; [e setVertexBytes:&seen length:sizeof seen atIndex:0]; [e setFragmentBytes:&seen length:sizeof seen atIndex:1];
    [e drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4 instanceCount:cells];
    [e endEncoding]; [buffer commit]; [buffer waitUntilCompleted];
    if (buffer.error) {NSLog(@"%@", buffer.error); return 2;}
    [to getBytes:got bytesPerRow:W * 4 fromRegion:all mipmapLevel:0];
    int bones = 0;
    for (uint32_t i = 0; i < cells; i++) bones += __builtin_popcount(seen.cell[i].bones) + __builtin_popcount(seen.cell[i].sticks) + __builtin_popcount(seen.cell[i].balls);
    printf("HandsPicture: %u cells with %.1f parts\n", cells, (double)bones / cells);
    if (argc > 2) {
        NSMutableData *d = [NSMutableData dataWithBytes:"P6 1920 1200 255\n" length:17];
        for (int i = 0; i < W * H; i++) [d appendBytes:got + 4 * i length:3];
        [d writeToFile:@(argv[2]) atomically:NO];
    }
    // No key shines through at any joint, and most show their red ball (a finger that points away has a stick before some), but for those behind the plate.
    int shown = 0, hidden = 0, red = 0;
    for (int j = 1; j < AXRPUCK_HANDS_JOINTS; j++) {
        const float *const p = hand.joint[j], x = ((p[0] - kSide) / -p[2] + 0.75f) / 1.5f * W, y = (0.47f - p[1] / -p[2]) / 0.94f * H;
        if (x < 2 || y < 2 || x > W - 3 || y > H - 3) continue;
        const uint8_t *const was = picture + 4 * ((int)y * W + (int)x), *const is = got + 4 * ((int)y * W + (int)x);
        const bool plate = was[2] == 200, same = abs(is[0] - was[0]) < 4 && abs(is[2] - was[2]) < 4;
        if (plate) {CHECK(same); hidden++;} else {CHECK(is[3] == 255 && is[1] < 200); shown++; red += is[0] > 120 && is[0] > 2 * is[2];}
    }
    int outside = 0;
    for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) if (x < seen.rect[0] * W - 1 || x > seen.rect[2] * W + 1 || y < seen.rect[1] * H - 1 || y > seen.rect[3] * H + 1)
        outside += memcmp(got + 4 * (y * W + x), picture + 4 * (y * W + x), 3) != 0;
    printf("HandsPicture: %d joints shown, %d of them red, %d behind the plate, %d pixels changed elsewhere\n", shown, red, hidden, outside);
    CHECK(shown >= 12 && red >= 11 && hidden >= 3 && !outside);
    static const axrpuck_moves none;
    buffer = [[device newCommandQueue] commandBuffer];
    e = [buffer renderCommandEncoderWithDescriptor:pass];
    [e setFragmentBytes:&moves length:sizeof moves atIndex:0]; [e setFragmentTexture:colour atIndex:0]; [e setFragmentTexture:little atIndex:5];
    [e setRenderPipelineState:state[0]]; [e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [e setRenderPipelineState:state[2]]; [e setVertexBytes:&seen length:sizeof seen atIndex:0]; [e setFragmentBytes:&none length:sizeof none atIndex:0]; [e setFragmentBytes:&seen length:sizeof seen atIndex:1];
    [e drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4 instanceCount:cells];
    [e endEncoding]; [buffer commit]; [buffer waitUntilCompleted];
    if (buffer.error) {NSLog(@"%@", buffer.error); return 2;}
    [to getBytes:got bytesPerRow:W * 4 fromRegion:all mipmapLevel:0];
    int open = 0, light = 0;
    for (int j = 1; j < AXRPUCK_HANDS_JOINTS; j++) {
        const float *const p = hand.joint[j], x = ((p[0] - kSide) / -p[2] + 0.75f) / 1.5f * W, y = (0.47f - p[1] / -p[2]) / 0.94f * H;
        if (x < 2 || y < 2 || x > W - 3 || y > H - 3) continue;
        const uint8_t *const is = got + 4 * ((int)y * W + (int)x);
        CHECK(is[3] < 3); open++; light += is[0] > 120 && is[0] > 2 * is[2];
    }
    CHECK(open >= 15 && light >= 11);
    puts("HandsPicture passed");
    return 0;
}}
