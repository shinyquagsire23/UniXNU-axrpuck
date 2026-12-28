// nm-steps [PLUGIN]: small Metal checks in order, each named before it runs, so that a hang or a crash names its step.
// With PLUGIN (a Metal driver's executable) that driver is loaded into this process only; without, the system's device is used.
// The shaders come from steps.metallib next to the program (mkmetallib). Exit status: 0 all good, 1 a step failed, 3 no device.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <IOKit/IOKitLib.h>
#import <objc/message.h>
#include <dlfcn.h>
#include <simd/simd.h>
#include <functional>
#include <string>

static id<MTLDevice> gDevice;
static id<MTLCommandQueue> gQueue;
static id<MTLLibrary> gLibrary;
static int gBad;

struct Failure {std::string why;};
[[noreturn]] static void fail(NSString *why) {throw Failure{why.UTF8String};}

static id<MTLDevice> device(const char *plugin) {
    if (!plugin) return MTLCreateSystemDefaultDevice();
    if (!dlopen(plugin, RTLD_NOW | RTLD_LOCAL)) {printf("dlopen: %s\n", dlerror()); return nil;}
    Class type = NSClassFromString(@"NMV2PluginDevice") ?: NSClassFromString(@"NativeAdrenoMetalDevice");
    const io_service_t port = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("AGXAccelerator"));
    printf("driver class %s, service %#x\n", type ? class_getName(type) : "missing", port);
    if (!type || !port) return nil;
    // An initializer takes its receiver and hands back another object: ARC has to be told, through objc_msgSend.
    typedef id (*Init)(__attribute__((ns_consumed)) id, SEL, io_service_t) __attribute__((ns_returns_retained));
    return ((Init)objc_msgSend)([type alloc], sel_registerName("initWithAcceleratorPort:"), port);
}

static void step(const char *name, std::function<void()> body) {
    printf("step %s ...\n", name);
    @autoreleasepool {
        @try {
            try {
                const uint64_t from = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
                body();
                printf("ok   %s (%.1f ms)\n", name, (clock_gettime_nsec_np(CLOCK_UPTIME_RAW) - from) * 1e-6);
            } catch (const Failure &f) {++gBad; printf("BAD  %s: %s\n", name, f.why.c_str());}
        } @catch (NSException *e) {++gBad; printf("BAD  %s: exception %s\n", name, e.reason.UTF8String);}
    }
}

static id<MTLFunction> function(NSString *name) {
    id<MTLFunction> f = [gLibrary newFunctionWithName:name];
    if (!f) fail([@"no function " stringByAppendingString:name]);
    return f;
}

static void finish(id<MTLCommandBuffer> c) {
    [c commit];
    [c waitUntilCompleted];
    if (c.status != MTLCommandBufferStatusCompleted) fail([NSString stringWithFormat:@"command buffer status %lu: %@", (unsigned long)c.status, c.error]);
}

static id<MTLBuffer> buffer(size_t bytes, const void *from = nullptr) {
    id<MTLBuffer> b = from ? [gDevice newBufferWithBytes:from length:bytes options:MTLResourceStorageModeShared]
                           : [gDevice newBufferWithLength:bytes options:MTLResourceStorageModeShared];
    if (!b || !b.contents) fail(@"no buffer");
    if (!from) memset(b.contents, 0, bytes);
    return b;
}

static id<MTLTexture> texture(MTLPixelFormat format, int size, MTLTextureUsage usage, int samples = 1) {
    MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format width:size height:size mipmapped:NO];
    d.storageMode = MTLStorageModePrivate;
    d.usage = usage;
    if (samples > 1) {d.textureType = MTLTextureType2DMultisample; d.sampleCount = samples;}
    id<MTLTexture> t = [gDevice newTextureWithDescriptor:d];
    if (!t) fail(@"no texture");
    return t;
}

static void compute(NSString *name, int threads, int group, std::function<void(id<MTLComputeCommandEncoder>)> bind, bool square = false) {
    NSError *error = nil;
    id<MTLComputePipelineState> p = [gDevice newComputePipelineStateWithFunction:function(name) error:&error];
    if (!p) fail([NSString stringWithFormat:@"pipeline: %@", error.localizedDescription]);
    id<MTLCommandBuffer> c = [gQueue commandBuffer];
    id<MTLComputeCommandEncoder> e = [c computeCommandEncoder];
    [e setComputePipelineState:p];
    bind(e);
    [e dispatchThreadgroups:MTLSizeMake(threads / group, square ? threads / group : 1, 1) threadsPerThreadgroup:MTLSizeMake(group, square ? group : 1, 1)];
    [e endEncoding];
    finish(c);
}

struct Pass {
    MTLPixelFormat format = MTLPixelFormatRGBA8Unorm;
    NSString *vertex = @"corner", *fragment = @"flat_color";
    bool blend = false, depth = false, layout = false;
    int samples = 1;
};

static id<MTLRenderPipelineState> pipeline(const Pass &w) {
    MTLRenderPipelineDescriptor *d = [MTLRenderPipelineDescriptor new];
    d.vertexFunction = function(w.vertex);
    d.fragmentFunction = function(w.fragment);
    d.rasterSampleCount = w.samples;
    d.colorAttachments[0].pixelFormat = w.format;
    if (w.depth) d.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
    if (w.blend) {
        d.colorAttachments[0].blendingEnabled = YES;
        d.colorAttachments[0].sourceRGBBlendFactor = MTLBlendFactorSourceAlpha;
        d.colorAttachments[0].destinationRGBBlendFactor = MTLBlendFactorOneMinusSourceAlpha;
    }
    if (w.layout) {
        // From the function's own list, as RealityKit does it.
        MTLVertexDescriptor *v = [MTLVertexDescriptor new];
        NSArray<MTLVertexAttribute *> *list = d.vertexFunction.vertexAttributes;
        if (list.count != 2) fail([NSString stringWithFormat:@"%lu vertex attributes, not 2", (unsigned long)list.count]);
        for (MTLVertexAttribute *a in list) {
            const bool at = [a.name isEqual:@"at"];
            if (!a.active || a.attributeType != (at ? MTLDataTypeFloat3 : MTLDataTypeFloat4)) fail([@"vertex attribute " stringByAppendingString:a.name]);
            v.attributes[a.attributeIndex].format = at ? MTLVertexFormatFloat3 : MTLVertexFormatUChar4Normalized;
            v.attributes[a.attributeIndex].offset = at ? 0 : 12;
        }
        v.layouts[0].stride = 16;
        d.vertexDescriptor = v;
    }
    NSError *error = nil;
    id<MTLRenderPipelineState> p = [gDevice newRenderPipelineStateWithDescriptor:d error:&error];
    if (!p) fail([NSString stringWithFormat:@"pipeline: %@", error.localizedDescription]);
    return p;
}

constexpr int S = 64;

static void compare(id<MTLTexture> t, std::function<uint32_t(int, int)> want, int slack = 1, int slice = 0, int w = S, int h = S) {
    id<MTLBuffer> back = buffer(256 * h);
    id<MTLCommandBuffer> c = [gQueue commandBuffer];
    id<MTLBlitCommandEncoder> e = [c blitCommandEncoder];
    [e copyFromTexture:t sourceSlice:slice sourceLevel:0 sourceOrigin:MTLOriginMake(0, 0, 0) sourceSize:MTLSizeMake(w, h, 1)
              toBuffer:back destinationOffset:0 destinationBytesPerRow:256 destinationBytesPerImage:256 * h];
    [e endEncoding];
    finish(c);
    int wrong = 0, x0 = 0, y0 = 0;
    uint32_t got = 0, meant = 0;
    for (int y = 0; y < h; ++y) for (int x = 0; x < w; ++x) {
        uint32_t a, b = want(x, y);
        memcpy(&a, (const char *)back.contents + y * 256 + x * 4, 4);
        bool off = false;
        for (int n = 0; n < 32; n += 8) off |= abs(int(a >> n & 255) - int(b >> n & 255)) > slack;
        if (off && !wrong++) {x0 = x; y0 = y; got = a; meant = b;}
    }
    if (wrong) fail([NSString stringWithFormat:@"%d of %d pixels wrong, first at %d,%d: %08x, not %08x", wrong, w * h, x0, y0, got, meant]);
}

static uint32_t rgba(int r, int g, int b, int a = 255) {return uint32_t(r | g << 8 | b << 16 | a << 24);}

// Two triangles over x0..x1, y0..y1 (0 to 1, y down) at a depth, in one color.
static void rectangle(id<MTLRenderCommandEncoder> e, float x0, float y0, float x1, float y1, float z, simd_float4 color) {
    auto p = [&](float x, float y) {return simd_make_float4(x * 2 - 1, 1 - y * 2, z, 1);};
    const simd_float4 at[6] = {p(x0, y0), p(x1, y0), p(x0, y1), p(x1, y0), p(x1, y1), p(x0, y1)}, colors[6] = {color, color, color, color, color, color};
    [e setVertexBytes:at length:sizeof at atIndex:0];
    [e setVertexBytes:colors length:sizeof colors atIndex:1];
    [e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:6];
}

static void draw(id<MTLTexture> to, const Pass &w, std::function<void(id<MTLRenderCommandEncoder>)> body, MTLLoadAction load = MTLLoadActionClear) {
    MTLRenderPassDescriptor *d = [MTLRenderPassDescriptor renderPassDescriptor];
    id<MTLTexture> many = w.samples > 1 ? texture(w.format, S, MTLTextureUsageRenderTarget, w.samples) : nil;
    d.colorAttachments[0].texture = many ?: to;
    d.colorAttachments[0].resolveTexture = many ? to : nil;
    d.colorAttachments[0].loadAction = load;
    d.colorAttachments[0].storeAction = many ? MTLStoreActionMultisampleResolve : MTLStoreActionStore;
    d.colorAttachments[0].clearColor = MTLClearColorMake(0, 0, 1, 1);
    if (w.depth) {
        d.depthAttachment.texture = texture(MTLPixelFormatDepth32Float, S, MTLTextureUsageRenderTarget, w.samples);
        d.depthAttachment.loadAction = MTLLoadActionClear;
        d.depthAttachment.storeAction = MTLStoreActionDontCare;
        d.depthAttachment.clearDepth = 1;
    }
    id<MTLRenderPipelineState> p = body ? pipeline(w) : nil;
    id<MTLCommandBuffer> c = [gQueue commandBuffer];
    id<MTLRenderCommandEncoder> e = [c renderCommandEncoderWithDescriptor:d];
    if (!e) fail(@"no render encoder");
    if (p) [e setRenderPipelineState:p];
    if (w.depth) {
        MTLDepthStencilDescriptor *s = [MTLDepthStencilDescriptor new];
        s.depthCompareFunction = MTLCompareFunctionLess;
        s.depthWriteEnabled = YES;
        [e setDepthStencilState:[gDevice newDepthStencilStateWithDescriptor:s]];
    }
    if (body) body(e);
    [e endEncoding];
    finish(c);
}

int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IONBF, 0);
    @autoreleasepool {
        gDevice = device(argc > 1 ? argv[1] : nullptr);
        if (!gDevice) {printf("no device\n"); return 3;}
        printf("device %s (%s)\n", gDevice.name.UTF8String, class_getName([gDevice class]));
        gQueue = [gDevice newCommandQueue];
        const std::string self = argv[0], place = self.substr(0, self.rfind('/') + 1) + "steps.metallib";
        NSData *data = [NSData dataWithContentsOfFile:@(place.c_str())];
        NSError *error = nil;
        gLibrary = data ? [gDevice newLibraryWithData:dispatch_data_create(data.bytes, data.length, nil, DISPATCH_DATA_DESTRUCTOR_DEFAULT) error:&error] : nil;
        if (!gQueue || !gLibrary) {printf("queue %d, library %s: %s\n", gQueue != nil, place.c_str(), error.localizedDescription.UTF8String ?: "none"); return 3;}

        step("blit fill", [] {
            id<MTLBuffer> b = buffer(4096);
            id<MTLCommandBuffer> c = [gQueue commandBuffer];
            id<MTLBlitCommandEncoder> e = [c blitCommandEncoder];
            [e fillBuffer:b range:NSMakeRange(0, 4096) value:0x5a];
            [e endEncoding];
            finish(c);
            for (int i = 0; i < 4096; ++i) if (((uint8_t *)b.contents)[i] != 0x5a) fail([NSString stringWithFormat:@"byte %d is %02x", i, ((uint8_t *)b.contents)[i]]);
        });
        step("compute fill", [] {
            id<MTLBuffer> b = buffer(4096 * 4);
            const uint32_t seed = 77;
            compute(@"fill", 4096, 64, [&](id<MTLComputeCommandEncoder> e) {[e setBuffer:b offset:0 atIndex:0]; [e setBytes:&seed length:4 atIndex:1];});
            for (uint32_t i = 0; i < 4096; ++i) if (((uint32_t *)b.contents)[i] != i * 2654435761u + 77) fail([NSString stringWithFormat:@"word %u is %08x", i, ((uint32_t *)b.contents)[i]]);
        });
        step("tables of constants", [] {
            id<MTLBuffer> b = buffer(1024 * 4);
            const uint32_t stride = 37;
            compute(@"read_tables", 1024, 64, [&](id<MTLComputeCommandEncoder> e) {[e setBuffer:b offset:0 atIndex:0]; [e setBytes:&stride length:4 atIndex:1];});
            for (uint32_t i = 0; i < 1024; ++i) {
                const uint32_t at = i * stride & 1023, want = ((at * 7 + 3) & 255) + ((((at % 341) * 3 + 2) * 7 + 3) & 255) * 256 + (i % 3 * 3 + 2) * 65536;
                if (((uint32_t *)b.contents)[i] != want) fail([NSString stringWithFormat:@"word %u is %x, not %x", i, ((uint32_t *)b.contents)[i], want]);
            }
        });
        step("compute groups", [] {
            id<MTLBuffer> b = buffer(256 * 4);
            compute(@"groups", 256, 32, [&](id<MTLComputeCommandEncoder> e) {[e setBuffer:b offset:0 atIndex:0]; [e setThreadgroupMemoryLength:128 atIndex:0];});
            for (uint32_t i = 0; i < 256; ++i) if (((uint32_t *)b.contents)[i] != 528000 + i / 32) fail([NSString stringWithFormat:@"word %u is %u", i, ((uint32_t *)b.contents)[i]]);
        });
        for (bool memory : {false, true}) step(memory ? "halves of a word, memory" : "halves of a word", [=] {
            const uint32_t n = 1 << 16;
            id<MTLBuffer> b = buffer(n * 4);
            const _Float16 k[4] = {1, (_Float16)(memory ? 3 : 1), 2, 1};
            compute(memory ? @"packed_memory" : @"packed_pair", n, 64, [&](id<MTLComputeCommandEncoder> e) {
                [e setBuffer:b offset:0 atIndex:0];
                [e setBytes:k length:sizeof k atIndex:1];
            });
            uint32_t wrong[2] = {}, first = n;
            for (uint32_t i = 0; i < n; ++i) {
                const float a = i & 255, c = i >> 3 & 255;
                float want[2];
                if (memory) {
                    float kept[2] = {a, c};
                    kept[i >> 5 & 1] *= 3;
                    want[0] = a * 2 + kept[1]; want[1] = c * 2 + kept[0];
                } else {
                    const uint16_t low = (i * 40503u & 0x3ff) | 0x3c00, high = (i * 25173u & 0x3ff) | 0x3c00;
                    _Float16 l, h;
                    memcpy(&l, &low, 2); memcpy(&h, &high, 2);
                    want[0] = (_Float16)(a + (float)h); want[1] = (_Float16)(c + (float)l);
                }
                const _Float16 *is = (const _Float16 *)b.contents + i * 2;
                for (int j = 0; j < 2; ++j) if (is[j] != (_Float16)want[j]) {++wrong[j]; if (first == n) first = i;}
            }
            if (first != n) fail([NSString stringWithFormat:@"%u and %u of %u wrong, first at %u: %g %g", wrong[0], wrong[1], n, first,
                                  (double)((const _Float16 *)b.contents)[first * 2], (double)((const _Float16 *)b.contents)[first * 2 + 1]]);
        });
        step("compute texture", [] {
            id<MTLTexture> t = texture(MTLPixelFormatRGBA8Unorm, S, MTLTextureUsageShaderWrite | MTLTextureUsageShaderRead);
            compute(@"paint", S, 8, [&](id<MTLComputeCommandEncoder> e) {[e setTexture:t atIndex:0];}, true);
            compare(t, [](int x, int y) {return rgba(x, y, 64);});
        });
        const MTLTextureUsage target = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
        step("clear", [=] {
            id<MTLTexture> t = texture(MTLPixelFormatRGBA8Unorm, S, target);
            draw(t, {}, nullptr);
            compare(t, [](int, int) {return rgba(0, 0, 255);});
        });
        step("rectangle", [=] {
            id<MTLTexture> t = texture(MTLPixelFormatRGBA8Unorm, S, target);
            draw(t, {}, [](id<MTLRenderCommandEncoder> e) {rectangle(e, 0.25, 0.25, 0.75, 0.5, 0, simd_make_float4(1, 0.2, 0, 1));});
            compare(t, [](int x, int y) {return x >= 16 && x < 48 && y >= 16 && y < 32 ? rgba(255, 51, 0) : rgba(0, 0, 255);});
        });
        step("interpolated", [=] {
            id<MTLTexture> t = texture(MTLPixelFormatRGBA8Unorm, S, target);
            draw(t, {}, [](id<MTLRenderCommandEncoder> e) {
                const simd_float4 at[3] = {{-1, 1, 0, 1}, {3, 1, 0, 1}, {-1, -3, 0, 1}}, colors[3] = {{0, 0, 0, 1}, {2, 0, 0, 1}, {0, 2, 0, 1}};
                [e setVertexBytes:at length:sizeof at atIndex:0];
                [e setVertexBytes:colors length:sizeof colors atIndex:1];
                [e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
            });
            compare(t, [](int x, int y) {return rgba(int((x + 0.5) / S * 255 + 0.5), int((y + 0.5) / S * 255 + 0.5), 0);}, 2);
        });
        step("quad votes", [=] {
            id<MTLTexture> t = texture(MTLPixelFormatRGBA8Unorm, S, target);
            Pass w; w.fragment = @"quad_votes";
            draw(t, w, [](id<MTLRenderCommandEncoder> e) {rectangle(e, 0, 0, 1, 1, 0, simd_make_float4(0, 0, 0, 0));});
            compare(t, [](int x, int y) {
                const uint32_t number = uint32_t(x / 2 + y / 2 * 32), bits = number * 2654435761u >> 20 & 15;
                if (number % 3 == 0) return rgba(0, 0, 153);
                return rgba(bits ? 255 : 0, bits == 15 ? 255 : 0, bits >> (x % 2 + y % 2 * 2) & 1 ? 255 : 0);
            });
        });
        step("vertex fetch, index, instances", [=] {
            id<MTLTexture> t = texture(MTLPixelFormatRGBA8Unorm, S, target);
            struct V {float x, y, z; uint32_t color;};
            const V corners[4] = {{-1, 1, 0, 0xff00ff00}, {-0.5, 1, 0, 0xff00ff00}, {-1, -1, 0, 0xff00ff00}, {-0.5, -1, 0, 0xff00ff00}};
            const uint16_t order[6] = {0, 1, 2, 1, 3, 2};
            Pass w; w.vertex = @"fetched"; w.layout = true;
            id<MTLBuffer> v = buffer(sizeof corners, corners), i = buffer(sizeof order, order);
            draw(t, w, [&](id<MTLRenderCommandEncoder> e) {
                [e setVertexBuffer:v offset:0 atIndex:0];
                [e drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:6 indexType:MTLIndexTypeUInt16 indexBuffer:i indexBufferOffset:0 instanceCount:2];
            });
            compare(t, [](int x, int) {return x % 32 < 16 ? rgba(0, 255, 0) : rgba(0, 0, 255);});
        });
        for (bool linear : {false, true}) step(linear ? "textured, linear" : "textured, nearest", [=] {
            id<MTLTexture> t = texture(MTLPixelFormatRGBA8Unorm, S, target), from = texture(MTLPixelFormatRGBA8Unorm, S, MTLTextureUsageShaderWrite | MTLTextureUsageShaderRead);
            compute(@"paint", S, 8, [&](id<MTLComputeCommandEncoder> e) {[e setTexture:from atIndex:0];}, true);
            MTLSamplerDescriptor *s = [MTLSamplerDescriptor new];
            if (linear) s.minFilter = s.magFilter = MTLSamplerMinMagFilterLinear;
            id<MTLSamplerState> sampler = [gDevice newSamplerStateWithDescriptor:s];
            Pass w; w.fragment = @"textured";
            draw(t, w, [&](id<MTLRenderCommandEncoder> e) {
                [e setFragmentTexture:from atIndex:0];
                [e setFragmentSamplerState:sampler atIndex:0];
                rectangle(e, 0, 0, 1, 1, 0, simd_make_float4(0, 0, 0, 0));
            });
            compare(t, [](int x, int y) {return rgba(x, y, 64);});
        });
        // As large as wakeboardd's boot logo, more than one object of our kernel driver holds. Uploaded in bands, its levels made by the GPU.
        step("8184x8184, 13 levels", [=] {
            const NSUInteger side = 8184, band = 132;
            MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm width:side height:side mipmapped:YES];
            d.storageMode = MTLStorageModeShared;
            d.usage = MTLTextureUsageShaderRead;
            id<MTLTexture> from = [gDevice newTextureWithDescriptor:d], t = texture(MTLPixelFormatRGBA8Unorm, S, target);
            if (!from) fail(@"no texture");
            if (from.width != side || from.height != side || from.mipmapLevelCount != 13) fail(@"reports another size");
            std::vector<uint32_t> rows(side * band);
            for (NSUInteger top = 0; top < side; top += band) {
                for (NSUInteger y = 0; y < band; ++y) for (NSUInteger x = 0; x < side; ++x) rows[y * side + x] = rgba(int(x * S / side), int((top + y) * S / side), 64);
                [from replaceRegion:MTLRegionMake2D(0, top, side, band) mipmapLevel:0 withBytes:rows.data() bytesPerRow:side * 4];
            }
            id<MTLCommandBuffer> c = [gQueue commandBuffer];
            id<MTLBlitCommandEncoder> e = [c blitCommandEncoder];
            [e generateMipmapsForTexture:from];
            [e endEncoding];
            finish(c);
            MTLSamplerDescriptor *sd = [MTLSamplerDescriptor new];
            sd.minFilter = sd.magFilter = MTLSamplerMinMagFilterLinear;
            sd.mipFilter = MTLSamplerMipFilterNearest;
            id<MTLSamplerState> sampler = [gDevice newSamplerStateWithDescriptor:sd];
            Pass w; w.fragment = @"textured";
            draw(t, w, [&](id<MTLRenderCommandEncoder> r) {
                [r setFragmentTexture:from atIndex:0];
                [r setFragmentSamplerState:sampler atIndex:0];
                rectangle(r, 0, 0, 1, 1, 0, simd_make_float4(0, 0, 0, 0));
            });
            compare(t, [](int x, int y) {return rgba(x, y, 64);});
        });
        step("blending", [=] {
            id<MTLTexture> t = texture(MTLPixelFormatRGBA8Unorm, S, target);
            Pass w; w.blend = true;
            draw(t, w, [](id<MTLRenderCommandEncoder> e) {rectangle(e, 0, 0, 0.5, 1, 0, simd_make_float4(1, 0, 0, 0.5));});
            compare(t, [](int x, int) {return x < 32 ? rgba(128, 0, 128, 128) : rgba(0, 0, 255);});
        });
        step("depth", [=] {
            id<MTLTexture> t = texture(MTLPixelFormatRGBA8Unorm, S, target);
            Pass w; w.depth = true;
            draw(t, w, [](id<MTLRenderCommandEncoder> e) {
                rectangle(e, 0, 0, 0.5, 1, 0.3, simd_make_float4(1, 0, 0, 1));
                rectangle(e, 0, 0, 1, 1, 0.6, simd_make_float4(0, 1, 0, 1));
            });
            compare(t, [](int x, int) {return x < 32 ? rgba(255, 0, 0) : rgba(0, 255, 0);});
        });
        step("load and add (framebuffer fetch)", [=] {
            id<MTLTexture> t = texture(MTLPixelFormatRGBA8Unorm, S, target);
            draw(t, {}, nullptr);
            Pass w; w.fragment = @"fetch_add";
            draw(t, w, [](id<MTLRenderCommandEncoder> e) {
                for (int i = 0; i < 2; ++i) rectangle(e, 0, 0, 0.5, 1, 0, simd_make_float4(0.2, 0.1, 0, 1));
            }, MTLLoadActionLoad);
            compare(t, [](int x, int) {return x < 32 ? rgba(102, 51, 255) : rgba(0, 0, 255);}, 2);
        });
        step("4 samples, resolved", [=] {
            id<MTLTexture> t = texture(MTLPixelFormatRGBA8Unorm, S, target);
            Pass w; w.samples = 4;
            draw(t, w, [](id<MTLRenderCommandEncoder> e) {rectangle(e, 0, 0, 0.5, 1, 0, simd_make_float4(1, 0, 0, 1));});
            compare(t, [](int x, int) {return x < 32 ? rgba(255, 0, 0) : rgba(0, 0, 255);});
        });
        step("4 samples, depth", [=] {
            id<MTLTexture> t = texture(MTLPixelFormatRGBA8Unorm, S, target);
            Pass w; w.samples = 4; w.depth = true;
            draw(t, w, [](id<MTLRenderCommandEncoder> e) {
                rectangle(e, 0, 0, 0.5, 1, 0.3, simd_make_float4(1, 0, 0, 1));
                rectangle(e, 0, 0, 1, 1, 0.6, simd_make_float4(0, 1, 0, 1));
            });
            compare(t, [](int x, int) {return x < 32 ? rgba(255, 0, 0) : rgba(0, 255, 0);});
        });
        for (int kind = 0; kind < 4; ++kind) step((const char *[]) {"two views", "two views, indexed", "two views, indirect", "two views, indexed indirect"}[kind], [=] {
            MTLTextureDescriptor *t2 = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm width:S height:S mipmapped:NO];
            t2.textureType = MTLTextureType2DArray;
            t2.arrayLength = 2;
            t2.storageMode = MTLStorageModePrivate;
            t2.usage = target;
            id<MTLTexture> t = [gDevice newTextureWithDescriptor:t2];
            MTLRenderPipelineDescriptor *d = [MTLRenderPipelineDescriptor new];
            d.vertexFunction = function(@"view_corner");
            d.fragmentFunction = function(@"view_color");
            d.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA8Unorm;
            d.inputPrimitiveTopology = MTLPrimitiveTopologyClassTriangle;
            d.maxVertexAmplificationCount = 2;
            NSError *error = nil;
            id<MTLRenderPipelineState> p = [gDevice newRenderPipelineStateWithDescriptor:d error:&error];
            if (!p) fail([NSString stringWithFormat:@"pipeline: %@", error.localizedDescription]);
            const uint16_t indices[6] = {5, 4, 3, 2, 1, 0};
            const uint32_t plain[4] = {6, 1, 0, 0}, indexed[5] = {6, 1, 0, 0, 0};
            id<MTLBuffer> ib = buffer(sizeof indices, indices), ab = buffer(sizeof indexed, kind == 3 ? (const void *)indexed : plain);
            MTLRenderPassDescriptor *r = [MTLRenderPassDescriptor renderPassDescriptor];
            r.colorAttachments[0].texture = t;
            r.colorAttachments[0].loadAction = MTLLoadActionClear;
            r.colorAttachments[0].storeAction = MTLStoreActionStore;
            r.colorAttachments[0].clearColor = MTLClearColorMake(0, 0, 0, 1);
            r.renderTargetArrayLength = 2;
            id<MTLCommandBuffer> c = [gQueue commandBuffer];
            id<MTLRenderCommandEncoder> e = [c renderCommandEncoderWithDescriptor:r];
            [e setRenderPipelineState:p];
            MTLVertexAmplificationViewMapping maps[2] = {{0, 0}, {0, 1}};
            [e setVertexAmplificationCount:2 viewMappings:maps];
            // The left half; the second amplification moves it to the right half.
            simd_float4 spots[6], colors[6];
            const float x[6] = {-1, 0, -1, 0, 0, -1}, y[6] = {-1, -1, 1, -1, 1, 1};
            for (int i = 0; i < 6; ++i) {spots[i] = simd_make_float4(x[i], y[i], 0, 1); colors[i] = simd_make_float4(1, 0, 0, 1);}
            [e setVertexBytes:spots length:sizeof spots atIndex:0];
            [e setVertexBytes:colors length:sizeof colors atIndex:1];
            [e setCullMode:MTLCullModeNone];
            const MTLPrimitiveType tri = MTLPrimitiveTypeTriangle;
            if (kind == 0) [e drawPrimitives:tri vertexStart:0 vertexCount:6];
            if (kind == 1) [e drawIndexedPrimitives:tri indexCount:6 indexType:MTLIndexTypeUInt16 indexBuffer:ib indexBufferOffset:0];
            if (kind == 2) [e drawPrimitives:tri indirectBuffer:ab indirectBufferOffset:0];
            if (kind == 3) [e drawIndexedPrimitives:tri indexType:MTLIndexTypeUInt16 indexBuffer:ib indexBufferOffset:0 indirectBuffer:ab indirectBufferOffset:0];
            [e endEncoding];
            finish(c);
            compare(t, [](int x, int) {return x < 32 ? rgba(255, 128, 0) : rgba(0, 0, 0);}, 1, 0);
            compare(t, [](int x, int) {return x < 32 ? rgba(0, 0, 0) : rgba(255, 128, 128);}, 1, 1);
        });
        // RealityKit's kind of pass: two views, 4 samples, depth, resolved; its size leaves the slices off page bounds.
        for (int samples : {1, 4}) step(samples == 1 ? "two views, depth, odd size" : "two views, depth, odd size, 4 samples", [=] {
            const int W = 50, H = 37;
            auto array = [&](MTLPixelFormat f, int n, MTLTextureUsage use) {
                MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:f width:W height:H mipmapped:NO];
                d.textureType = n > 1 ? MTLTextureType2DMultisampleArray : MTLTextureType2DArray;
                d.sampleCount = n;
                d.arrayLength = 2;
                d.storageMode = MTLStorageModePrivate;
                d.usage = use;
                return [gDevice newTextureWithDescriptor:d];
            };
            id<MTLTexture> last = array(MTLPixelFormatRGBA8Unorm, 1, target), depth = array(MTLPixelFormatDepth32Float, samples, MTLTextureUsageRenderTarget);
            id<MTLTexture> drawn = samples > 1 ? array(MTLPixelFormatRGBA8Unorm, samples, MTLTextureUsageRenderTarget) : last;
            MTLRenderPipelineDescriptor *d = [MTLRenderPipelineDescriptor new];
            d.vertexFunction = function(@"view_corner");
            d.fragmentFunction = function(@"view_color");
            d.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA8Unorm;
            d.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
            d.inputPrimitiveTopology = MTLPrimitiveTopologyClassTriangle;
            d.maxVertexAmplificationCount = 2;
            d.rasterSampleCount = samples;
            NSError *error = nil;
            id<MTLRenderPipelineState> p = [gDevice newRenderPipelineStateWithDescriptor:d error:&error];
            if (!p) fail([NSString stringWithFormat:@"pipeline: %@", error.localizedDescription]);
            MTLDepthStencilDescriptor *z = [MTLDepthStencilDescriptor new];
            z.depthCompareFunction = MTLCompareFunctionLess;
            z.depthWriteEnabled = YES;
            MTLRenderPassDescriptor *r = [MTLRenderPassDescriptor renderPassDescriptor];
            r.colorAttachments[0].texture = drawn;
            r.colorAttachments[0].loadAction = MTLLoadActionClear;
            r.colorAttachments[0].clearColor = MTLClearColorMake(0, 0, 0, 1);
            r.colorAttachments[0].storeAction = samples > 1 ? MTLStoreActionMultisampleResolve : MTLStoreActionStore;
            if (samples > 1) r.colorAttachments[0].resolveTexture = last;
            r.depthAttachment.texture = depth;
            r.depthAttachment.loadAction = MTLLoadActionClear;
            r.depthAttachment.clearDepth = 0.5;
            r.renderTargetArrayLength = 2;
            id<MTLCommandBuffer> c = [gQueue commandBuffer];
            id<MTLRenderCommandEncoder> e = [c renderCommandEncoderWithDescriptor:r];
            [e setRenderPipelineState:p];
            [e setDepthStencilState:[gDevice newDepthStencilStateWithDescriptor:z]];
            MTLVertexAmplificationViewMapping maps[2] = {{0, 0}, {0, 1}};
            [e setVertexAmplificationCount:2 viewMappings:maps];
            // In front of the cleared depth, then two that must lose: behind the first, and behind the clear.
            const float depths[3] = {0.2, 0.3, 0.7}, reds[3] = {1, 0.5, 0.25};
            for (int n = 0; n < 3; ++n) {
                simd_float4 spots[6], colors[6];
                const float x[6] = {-1, 0, -1, 0, 0, -1}, y[6] = {-1, -1, 1, -1, 1, 1};
                for (int i = 0; i < 6; ++i) {spots[i] = simd_make_float4(x[i], y[i], depths[n], 1); colors[i] = simd_make_float4(reds[n], 0, 0, 1);}
                [e setVertexBytes:spots length:sizeof spots atIndex:0];
                [e setVertexBytes:colors length:sizeof colors atIndex:1];
                [e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:6];
            }
            [e endEncoding];
            finish(c);
            compare(last, [](int x, int) {return x < 25 ? rgba(255, 128, 0) : rgba(0, 0, 0);}, 1, 0, W, H);
            compare(last, [](int x, int) {return x < 25 ? rgba(0, 0, 0) : rgba(255, 128, 128);}, 1, 1, W, H);
        });
        // A fragment function that reads the target finds its own slice there, over the clear and over an earlier draw.
        for (int kind = 0; kind < 5; ++kind) step((const char *[]) {"load and add, 2 slices", "load and add, 2 slices, 4 samples", "load and add, two views",
                                                                   "imageblock of 2 bytes, 2 slices", "imageblock of 40 bytes, 2 slices"}[kind], [=] {
            const int samples = kind == 1 ? 4 : 1;
            auto array = [&](int n) {
                MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm width:S height:S mipmapped:NO];
                d.textureType = n > 1 ? MTLTextureType2DMultisampleArray : MTLTextureType2DArray;
                d.sampleCount = n;
                d.arrayLength = 2;
                d.storageMode = MTLStorageModePrivate;
                d.usage = target;
                return [gDevice newTextureWithDescriptor:d];
            };
            id<MTLTexture> last = array(1), drawn = samples > 1 ? array(samples) : last;
            MTLRenderPipelineDescriptor *d = [MTLRenderPipelineDescriptor new];
            d.vertexFunction = function(kind == 2 ? @"view_plain" : @"layer_corner");
            d.fragmentFunction = function((NSString *[]) {@"layer_add", @"layer_add", @"view_add", @"small_add", @"large_add"}[kind]);
            d.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA8Unorm;
            d.inputPrimitiveTopology = MTLPrimitiveTopologyClassTriangle;
            if (kind == 2) d.maxVertexAmplificationCount = 2;
            d.rasterSampleCount = samples;
            NSError *error = nil;
            id<MTLRenderPipelineState> p = [gDevice newRenderPipelineStateWithDescriptor:d error:&error];
            if (!p) fail([NSString stringWithFormat:@"pipeline: %@", error.localizedDescription]);
            MTLRenderPassDescriptor *r = [MTLRenderPassDescriptor renderPassDescriptor];
            r.colorAttachments[0].texture = drawn;
            r.colorAttachments[0].loadAction = MTLLoadActionClear;
            r.colorAttachments[0].clearColor = MTLClearColorMake(0, 0, 1, 1);
            r.colorAttachments[0].storeAction = samples > 1 ? MTLStoreActionMultisampleResolve : MTLStoreActionStore;
            if (samples > 1) r.colorAttachments[0].resolveTexture = last;
            r.renderTargetArrayLength = 2;
            id<MTLRenderPipelineState> clear = nil;
            if (kind >= 3) {
                MTLTileRenderPipelineDescriptor *td = [MTLTileRenderPipelineDescriptor new];
                td.tileFunction = function(kind == 3 ? @"clear_small" : @"clear_large");
                td.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA8Unorm;
                td.threadgroupSizeMatchesTileSize = YES;
                clear = [gDevice newRenderPipelineStateWithTileDescriptor:td options:0 reflection:nil error:&error];
                if (!clear) fail([NSString stringWithFormat:@"tile pipeline: %@", error.localizedDescription]);
                r.imageblockSampleLength = kind == 3 ? 2 : 40;
                r.tileWidth = r.tileHeight = 32;
            }
            id<MTLCommandBuffer> c = [gQueue commandBuffer];
            id<MTLRenderCommandEncoder> e = [c renderCommandEncoderWithDescriptor:r];
            if (clear) {
                [e setRenderPipelineState:clear];
                [e dispatchThreadsPerTile:MTLSizeMake(32, 32, 1)];
            }
            [e setRenderPipelineState:p];
            MTLVertexAmplificationViewMapping maps[2] = {{0, 0}, {0, 1}};
            if (kind == 2) [e setVertexAmplificationCount:2 viewMappings:maps];
            simd_float4 spots[6];
            const float x[6] = {-1, 0, -1, 0, 0, -1}, y[6] = {-1, -1, 1, -1, 1, 1};
            for (int i = 0; i < 6; ++i) spots[i] = simd_make_float4(x[i], y[i], 0, 1);
            [e setVertexBytes:spots length:sizeof spots atIndex:0];
            for (int n = 0; n < 2; ++n) [e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:6 instanceCount:kind == 2 ? 1 : 2];
            [e endEncoding];
            finish(c);
            if (kind >= 3 && [gDevice.name hasPrefix:@"Apple"]) return;   // the Mac's own GPU keeps some members from draw to draw, not all
            compare(last, [](int x, int) {return x < 32 ? rgba(102, 0, 255) : rgba(0, 0, 255);}, 1, 0);
            const int second = kind >= 3 ? 102 : 204;   // imageblock data adds the same in both slices, but each to its own
            compare(last, [=](int x, int) {return x < 32 ? rgba(second, 0, 255) : rgba(0, 0, 255);}, 1, 1);
        });
        // A tile function between two draws, in a pass of one and of two slices. Its own bindings and the draws' must not mix.
        for (int slices : {1, 2}) step(slices == 1 ? "tile function" : "tile function, 2 slices", [=] {
            auto array = [&](int side, MTLStorageMode mode, MTLTextureUsage usage) {
                MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm width:side height:side mipmapped:NO];
                d.textureType = MTLTextureType2DArray;
                d.arrayLength = slices;
                d.storageMode = mode;
                d.usage = usage;
                return [gDevice newTextureWithDescriptor:d];
            };
            id<MTLTexture> first = array(S, MTLStorageModePrivate, target), second = array(S, MTLStorageModePrivate, target);
            id<MTLTexture> side = array(2, MTLStorageModeShared, MTLTextureUsageShaderRead);
            for (int i = 0; i < slices; ++i) {
                const uint32_t four[4] = {rgba(51 * (i + 1), 0, 0), rgba(51 * (i + 1), 0, 0), rgba(51 * (i + 1), 0, 0), rgba(51 * (i + 1), 0, 0)};
                [side replaceRegion:MTLRegionMake2D(0, 0, 2, 2) mipmapLevel:0 slice:i withBytes:four bytesPerRow:8 bytesPerImage:16];
            }
            NSError *error = nil;
            MTLRenderPipelineDescriptor *d = [MTLRenderPipelineDescriptor new];
            d.vertexFunction = function(@"layer_corner");
            d.fragmentFunction = function(@"both_colors");
            d.inputPrimitiveTopology = MTLPrimitiveTopologyClassTriangle;
            MTLTileRenderPipelineDescriptor *td = [MTLTileRenderPipelineDescriptor new];
            MTLFunctionConstantValues *constants = [MTLFunctionConstantValues new];   // compiled when the function is made, not with the pipeline
            const bool mixes = true;
            [constants setConstantValue:&mixes type:MTLDataTypeBool atIndex:0];
            td.tileFunction = [gLibrary newFunctionWithName:@"tile_mix" constantValues:constants error:&error];
            if (!td.tileFunction) fail([NSString stringWithFormat:@"tile function: %@", error.localizedDescription]);
            td.threadgroupSizeMatchesTileSize = YES;
            for (int i = 0; i < 2; ++i) d.colorAttachments[i].pixelFormat = td.colorAttachments[i].pixelFormat = MTLPixelFormatRGBA8Unorm;
            id<MTLRenderPipelineState> p = [gDevice newRenderPipelineStateWithDescriptor:d error:&error];
            if (!p) fail([NSString stringWithFormat:@"pipeline: %@", error.localizedDescription]);
            id<MTLRenderPipelineState> tile = [gDevice newRenderPipelineStateWithTileDescriptor:td options:0 reflection:nil error:&error];
            if (!tile) fail([NSString stringWithFormat:@"tile pipeline: %@", error.localizedDescription]);
            MTLRenderPassDescriptor *r = [MTLRenderPassDescriptor renderPassDescriptor];
            id<MTLTexture> into[2] = {first, second};
            for (int i = 0; i < 2; ++i) {
                r.colorAttachments[i].texture = into[i];
                r.colorAttachments[i].loadAction = MTLLoadActionClear;
                r.colorAttachments[i].clearColor = MTLClearColorMake(0, 0, i ? 0 : 1, 1);
                r.colorAttachments[i].storeAction = MTLStoreActionStore;
            }
            r.renderTargetArrayLength = slices;
            r.tileWidth = r.tileHeight = 32;
            id<MTLCommandBuffer> c = [gQueue commandBuffer];
            id<MTLRenderCommandEncoder> e = [c renderCommandEncoderWithDescriptor:r];
            simd_float4 spots[6];
            const float x[6] = {-1, 0, -1, 0, 0, -1}, y[6] = {-1, -1, 1, -1, 1, 1};
            for (int i = 0; i < 6; ++i) spots[i] = simd_make_float4(x[i], y[i], 0, 1);
            [e setVertexBytes:spots length:sizeof spots atIndex:0];
            [e setScissorRect:MTLScissorRect{0, 0, 16, S}];      // the draws', not the tile function's
            [e setRenderPipelineState:p];
            [e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:6 instanceCount:slices];
            const simd_float4 add = simd_make_float4(0, 0.4, 0, 0);
            [e setRenderPipelineState:tile];
            [e setTileBytes:&add length:sizeof add atIndex:0];
            [e setTileTexture:side atIndex:0];
            [e dispatchThreadsPerTile:MTLSizeMake(32, 32, 1)];
            [e setRenderPipelineState:p];
            [e setScissorRect:MTLScissorRect{0, 0, 8, S}];
            [e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:6 instanceCount:slices];
            [e endEncoding];
            finish(c);
            for (int i = 0; i < slices; ++i) {
                const int red = 51 * (i + 1);
                compare(first, [=](int x, int y) {
                    if (x < 8) return rgba(red, 0, 0);
                    const int green = y < 48 ? 102 : 0;
                    return x < 16 ? rgba(red, green, 0) : rgba(0, green, 255);
                }, 1, i);
                compare(second, [=](int x, int y) {
                    if (x < 8) return rgba(0, 255, 0);
                    if (y >= 48) return x < 16 ? rgba(0, 255, 0) : rgba(0, 0, 0);
                    return rgba(x < 16 ? 0 : 255, x % 32, red);
                }, 1, i);
            }
        });
        // As wakeboardd shares its screens: drawn through one texture, read through another made from its handle.
        for (int slices : {1, 2}) step(slices == 1 ? "shared texture" : "shared texture, 2 slices", [=] {
            MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm width:50 height:37 mipmapped:NO];
            if (slices > 1) d.textureType = MTLTextureType2DArray;
            d.arrayLength = slices;
            d.storageMode = MTLStorageModePrivate;
            d.usage = target;
            id<MTLTexture> t = [gDevice newSharedTextureWithDescriptor:d];
            if (!t) fail(@"no shared texture");
            for (int n = 0; n < slices; ++n) {
                MTLRenderPassDescriptor *r = [MTLRenderPassDescriptor renderPassDescriptor];
                r.colorAttachments[0].texture = t;
                r.colorAttachments[0].slice = n;
                r.colorAttachments[0].loadAction = MTLLoadActionClear;
                r.colorAttachments[0].clearColor = MTLClearColorMake(n ? 0 : 1, n ? 1 : 0, 0, 1);
                r.colorAttachments[0].storeAction = MTLStoreActionStore;
                id<MTLCommandBuffer> c = [gQueue commandBuffer];
                [[c renderCommandEncoderWithDescriptor:r] endEncoding];
                finish(c);
            }
            MTLSharedTextureHandle *handle = [t newSharedTextureHandle];
            if (!handle) fail(@"no handle");
            id<MTLTexture> same = [gDevice newSharedTextureWithHandle:handle];
            if (!same) fail(@"no texture from the handle");
            for (int n = 0; n < slices; ++n) compare(same, [n](int, int) {return n ? rgba(0, 255, 0) : rgba(255, 0, 0);}, 1, n, 50, 37);
        });
        printf("%s: %d steps failed\n", gBad ? "FAIL" : "PASS", gBad);
        return gBad != 0;
    }
}
