// SPDX-License-Identifier: BSD-2-Clause-Patent
// The picture AxrpuckMove.metal makes for the colour camera's place, against the same scene seen from there: a window at 1.2 m, and before it a
// hand's joints (balls of 1 cm at 0.3 to 0.42 m) and a plate of 9 x 4 cm at 0.35 m, as the clock beside a hand. On a Mac: SeatPicture AxrpuckMove.metal [DIRECTORY for the pictures]
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include "../AxrpuckMoveMath.h"
enum {W = 1920, H = 1200, STEP = 4};
static const float kSide = 0.0315f, kSeat[3] = {-0.00336f, 0.01472f, -0.03176f}, kTangents[4] = {0.75f, 0.75f, 0.47f, 0.47f}, kNear = 0.1f;
static float ball[21][3];
typedef struct {uint8_t c[4];} pixel;
// What the eye at `e` sees along (x, y, -1) * d: colour, and the distance d. 0: nothing.
static float look(const float e[3], float x, float y, pixel *out) {
    float best = 0;
    memset(out, 0, sizeof *out);
    for (int i = 0; i < 21; i++) {
        const float o[3] = {e[0] - ball[i][0], e[1] - ball[i][1], e[2] - ball[i][2]}, v[3] = {x, y, -1};
        const float a = x * x + y * y + 1, b = o[0] * v[0] + o[1] * v[1] + o[2] * v[2], c = o[0] * o[0] + o[1] * o[1] + o[2] * o[2] - 0.005f * 0.005f;
        const float q = b * b - a * c;
        if (q < 0) continue;
        const float d = (-b - sqrtf(q)) / a;
        if (d > 0 && (!best || d < best)) best = d, *out = (pixel){{40, 230, 255, 255}};
    }
    const float n = 0.35f + e[2], nx = e[0] + x * n, ny = e[1] + y * n;
    if (n > 0 && (!best || n < best) && fabsf(nx + 0.1f) < 0.045f && fabsf(ny + 0.02f) < 0.02f) best = n, *out = (pixel){{230, 60, 60, 255}};
    const float d = 1.2f + e[2], wx = e[0] + x * d, wy = e[1] + y * d;
    if (d > 0 && (!best || d < best) && fabsf(wx + 0.25f) < 0.4f && fabsf(wy - 0.1f) < 0.3f) {
        const int line = (int)floorf(wy / 0.02f) & 1, letter = (int)floorf(wx / 0.013f) & 1;
        best = d, *out = line && letter ? (pixel){{220, 220, 220, 255}} : (pixel){{40, 40, 40, 255}};
    }
    return best;
}
static void picture(const float e[3], pixel *c, float *z) {
    for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {
        const float u = (x + 0.5f) / W, v = (y + 0.5f) / H;
        const float d = look(e, u * (kTangents[0] + kTangents[1]) - kTangents[0], kTangents[2] - v * (kTangents[2] + kTangents[3]), &c[y * W + x]);
        if (z) z[y * W + x] = d ? kNear / d : 0;
    }
}
static void save(NSString *to, const pixel *p) {
    NSMutableData *d = [NSMutableData dataWithBytes:"P6 1920 1200 255\n" length:17];
    for (int i = 0; i < W * H; i++) [d appendBytes:p[i].c length:3];
    [d writeToFile:to atomically:NO];
}
static bool same(pixel a, pixel b) {for (int i = 0; i < 4; i++) if (abs(a.c[i] - b.c[i]) > 60) return false; return true;}
int main(int argc, char **argv) {@autoreleasepool {
    for (int f = 0; f < 5; f++) for (int j = 0; j < 4; j++) {       // fingers side by side, their tips nearest
        ball[f * 4 + j][0] = -0.02f + 0.022f * f + 0.004f * (f - 2) * j; ball[f * 4 + j][1] = -0.03f + 0.026f * j; ball[f * 4 + j][2] = -0.42f + 0.04f * j;
    }
    ball[20][0] = 0.02f; ball[20][1] = -0.09f; ball[20][2] = -0.42f;
    pixel *eye = malloc(W * H * 4), *second = malloc(W * H * 4), *want = malloc(W * H * 4), *got = malloc(W * H * 4); float *z = malloc(W * H * 4), *z2 = malloc(W * H * 4);
    picture((float[]){kSide, 0, 0}, eye, z); picture((float[]){-kSide, 0, 0}, second, z2); picture(kSeat, want, NULL);
    if (argc > 2) save([@(argv[2]) stringByAppendingString:@"/want.ppm"], want);
    id<MTLDevice> device = MTLCreateSystemDefaultDevice(); NSError *error = nil;
    id<MTLLibrary> library = [device newLibraryWithSource:[NSString stringWithContentsOfFile:@(argv[1]) encoding:NSUTF8StringEncoding error:nil] options:nil error:&error];
    if (!library) {NSLog(@"%@", error); return 2;}
    id<MTLTexture> (^make)(MTLPixelFormat, int, int, bool, MTLTextureUsage, MTLStorageMode) = ^(MTLPixelFormat f, int w, int h, bool array, MTLTextureUsage u, MTLStorageMode m) {
        MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:f width:w height:h mipmapped:NO];
        if (array) {d.textureType = MTLTextureType2DArray; d.arrayLength = 2;}
        d.usage = u; d.storageMode = m; return [device newTextureWithDescriptor:d];};
    const MTLRegion all = MTLRegionMake2D(0, 0, W, H);
    id<MTLTexture> colour = make(MTLPixelFormatRGBA8Unorm, W, H, true, MTLTextureUsageShaderRead, MTLStorageModeShared);
    id<MTLTexture> colour2 = make(MTLPixelFormatRGBA8Unorm, W, H, true, MTLTextureUsageShaderRead, MTLStorageModeShared);
    id<MTLTexture> deep = make(MTLPixelFormatDepth32Float, W, H, true, MTLTextureUsageShaderRead, MTLStorageModeShared);
    id<MTLTexture> little = make(MTLPixelFormatR32Float, W, H, false, MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite, MTLStorageModePrivate);
    id<MTLTexture> to = make(MTLPixelFormatRGBA8Unorm, W, H, false, MTLTextureUsageRenderTarget, MTLStorageModeShared);
    [colour replaceRegion:all mipmapLevel:0 slice:0 withBytes:eye bytesPerRow:W * 4 bytesPerImage:0];
    [colour2 replaceRegion:all mipmapLevel:0 slice:0 withBytes:second bytesPerRow:W * 4 bytesPerImage:0];
    [deep replaceRegion:all mipmapLevel:0 slice:0 withBytes:z2 bytesPerRow:W * 4 bytesPerImage:0];
    [deep replaceRegion:all mipmapLevel:0 slice:1 withBytes:z bytesPerRow:W * 4 bytesPerImage:0];
    const axrpuck_view drawn = {{0, 0, 0, 1}, {0, 0, 0}}, shown = axrpuck_view_from(&drawn, kSide, kSeat), shown2 = axrpuck_view_from(&drawn, -kSide, kSeat);
    axrpuck_moves moves = {0}; axrpuck_layer *l = &moves.layer[0];
    axrpuck_layer_move(&drawn, &shown, kSide, kTangents, 0, l);
    l->at[0][3] = 1; l->at[1][3] = 1; l->at[2][3] = H / STEP; l->depth[1] = kNear; l->depth[2] = 1;
    l->guess[0] = 1; l->guess[1] = 2; l->guess[2] = W / STEP; l->guess[3] = H / STEP;
    axrpuck_layer l2 = *l;
    axrpuck_layer_move(&drawn, &shown2, -kSide, kTangents, 0, &l2);
    l2.at[0][3] = 1; l2.at[1][3] = 1; l2.at[2][3] = 0;
    const float how[4] = {0.15f, 1, 0, 0}; const uint32_t small[2] = {W / STEP, H / STEP};
    id<MTLCommandQueue> queue = [device newCommandQueue];
    int bad[2] = {0};
    for (int k = 0; k < 2; k++) {       // as the display does it, then for the camera
        MTLRenderPipelineDescriptor *d = [MTLRenderPipelineDescriptor new];
        d.vertexFunction = [library newFunctionWithName:@"move_vertex"]; d.fragmentFunction = [library newFunctionWithName:k ? @"seat_fragment" : @"move_1"];
        d.colorAttachments[0].pixelFormat = to.pixelFormat;
        id<MTLRenderPipelineState> state = [device newRenderPipelineStateWithDescriptor:d error:&error];
        if (!state) {NSLog(@"%@", error); return 2;}
        id<MTLCommandBuffer> buffer = [queue commandBuffer];
        id<MTLComputeCommandEncoder> c = [buffer computeCommandEncoder];
        [c setTexture:deep atIndex:0]; [c setTexture:little atIndex:1]; 
        const MTLSize grids[3] = {{W / STEP, H / STEP, 2}, {W / STEP * 2, H / STEP * 2, 2}, {(W / STEP + 15) / 16, (H / STEP + 15) / 16, 2}};
        for (int i = 0; i < 3; i++) {           // as backboardd does it (AxrpuckDepth.h)
            [c setComputePipelineState:[device newComputePipelineStateWithFunction:[library newFunctionWithName:@[@"depth_small", @"depth_fine", @"depth_tiles"][i]] error:nil]];
            [c setBytes:i ? small : &small[1] length:i ? 8 : 4 atIndex:0];
            [c dispatchThreads:grids[i] threadsPerThreadgroup:MTLSizeMake(8, 8, 1)];
        }
        [c endEncoding];
        MTLRenderPassDescriptor *pass = [MTLRenderPassDescriptor renderPassDescriptor]; pass.colorAttachments[0].texture = to;
        pass.colorAttachments[0].loadAction = MTLLoadActionClear; pass.colorAttachments[0].storeAction = MTLStoreActionStore;
        id<MTLRenderCommandEncoder> e = [buffer renderCommandEncoderWithDescriptor:pass]; [e setRenderPipelineState:state];
        if (k) {
            [e setFragmentBytes:l length:sizeof *l atIndex:0]; [e setFragmentBytes:how length:16 atIndex:1];
            [e setFragmentTexture:colour atIndex:0]; [e setFragmentTexture:little atIndex:1];
            [e setFragmentBytes:&l2 length:sizeof l2 atIndex:2]; [e setFragmentTexture:colour2 atIndex:2]; [e setFragmentTexture:little atIndex:3];
        } else {[e setFragmentBytes:&moves length:sizeof moves atIndex:0]; [e setFragmentTexture:colour atIndex:0]; [e setFragmentTexture:little atIndex:5];}
        [e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3]; [e endEncoding]; [buffer commit]; [buffer waitUntilCompleted];
        printf("%.2f ms: ", (buffer.GPUEndTime - buffer.GPUStartTime) * 1e3);
        [to getBytes:got bytesPerRow:W * 4 fromRegion:all mipmapLevel:0];
        int balls = 0, lost = 0, extra = 0, other = 0;      // a pixel is right if the scene has its colour within two pixels: edges are not judged
        for (int y = 2; y < H - 2; y++) for (int x = 2; x < W - 2; x++) {
            bool right = false, rim = false; const pixel g = got[y * W + x], w = want[y * W + x];
            for (int i = -2; i <= 2 && !right; i++) for (int j = -2; j <= 2 && !right; j++) right = same(g, want[(y + i) * W + x + j]);
            const bool is = w.c[2] == 255; balls += is;
            for (int i = -2; i <= 2 && is && !rim; i++) for (int j = -2; j <= 2 && !rim; j++) rim = want[(y + i) * W + x + j].c[2] != 255;
            if (!right) {if (is) lost += !rim; else if (g.c[2] > g.c[0] + 60) extra++; else other++;}
        }
        printf("%s: of %d ball pixels %d wrong and not at the rim, %d ball pixels where none belong, %d others wrong\n", k ? "for the camera" : "as the display", balls, lost, extra, other);
        bad[k] = lost + extra;
        if (argc > 2) save([@(argv[2]) stringByAppendingFormat:@"/got%d.ppm", k], got);
        if (k && (lost * 200 > balls || extra * 50 > balls || other * 100 > W * H)) {puts("SeatPicture failed"); return 1;}
    }
    if (bad[0] < 10 * bad[1]) {puts("SeatPicture: the scene does not tell the two apart"); return 1;}
    puts("SeatPicture passed");
    return 0;
}}
