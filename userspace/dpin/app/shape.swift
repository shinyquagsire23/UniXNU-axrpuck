// What part of the picture the window shows, and whether each eye has its own. The bridge offers a computer 1920 by 1080 and nothing else, so another
// shape is a part of that: films and games with black bars, and 3D films with both eyes' pictures side by side.
import CoreGraphics
import RealityKit

enum Shape: String, CaseIterable, Identifiable {
    case whole, half, full, classic, wide, wider
    var id: Self {self}
    var name: String {
        switch self {
        case .whole: "16:9"
        case .half: "3D, Side by Side"
        case .full: "3D, Side by Side in Full Width"
        case .classic: "4:3"
        case .wide: "21:9"
        case .wider: "32:9"
        }
    }
    var symbol: String {
        switch self {
        case .whole: "rectangle"
        case .half, .full: "view.3d"
        case .classic: "rectangle.portrait.arrowtriangle.2.inward"
        case .wide, .wider: "pano.fill"
        }
    }
    var stereo: Bool {self == .half || self == .full}
    // The left eye's part of the picture, 0 to 1 from its upper left corner; the right eye's is `shift` further right.
    var part: CGRect {
        switch self {
        case .whole: CGRect(x: 0, y: 0, width: 1, height: 1)
        case .half: CGRect(x: 0, y: 0, width: 0.5, height: 1)
        case .full: CGRect(x: 0, y: 0.25, width: 0.5, height: 0.5)            // 3840 by 1080, made to fit
        case .classic: CGRect(x: 0.125, y: 0, width: 0.75, height: 1)
        case .wide: middle(21.0 / 9)
        case .wider: middle(32.0 / 9)
        }
    }
    var shift: Float {stereo ? 0.5 : 0}
    var aspect: Double {                                                       // of the window
        switch self {
        case .whole, .half, .full: 16.0 / 9
        case .classic: 4.0 / 3
        case .wide: 21.0 / 9
        case .wider: 32.0 / 9
        }
    }
    private func middle(_ aspect: Double) -> CGRect {
        let h = 16.0 / 9 / aspect
        return CGRect(x: 0, y: (1 - h) / 2, width: 1, height: h)
    }
    // From a place in the window, 0 to 1, to one in the picture.
    func inPicture(_ p: CGPoint) -> CGPoint {CGPoint(x: part.minX + p.x * part.width, y: part.minY + p.y * part.height)}
}

// The picture without light or tone mapping, each eye's from its own place: UnlitMaterial shows both eyes the same.
func stereoMaterial(_ picture: TextureResource, shift: Float) async throws -> ShaderGraphMaterial {
    var m = try await ShaderGraphMaterial(named: "/Root/Eyes", from: graph.data(using: .utf8)!)
    try m.setParameter(name: "picture", value: .textureResource(picture))
    try m.setParameter(name: "shift", value: .simd2Float(SIMD2(shift, 0)))
    return m
}
private let graph = """
#usda 1.0
(
    defaultPrim = "Root"
    metersPerUnit = 1
    upAxis = "Y"
)
def Xform "Root"
{
    def Material "Eyes"
    {
        asset inputs:picture
        float2 inputs:shift = (0, 0)
        token outputs:mtlx:surface.connect = </Root/Eyes/Surface.outputs:out>

        def Shader "Place"
        {
            uniform token info:id = "ND_texcoord_vector2"
            float2 outputs:out
        }
        def Shader "Eye"
        {
            uniform token info:id = "ND_realitykit_geometry_switch_cameraindex_vector2"
            float2 inputs:mono = (0, 0)
            float2 inputs:left = (0, 0)
            float2 inputs:right.connect = </Root/Eyes.inputs:shift>
            float2 outputs:out
        }
        def Shader "Sum"
        {
            uniform token info:id = "ND_add_vector2"
            float2 inputs:in1.connect = </Root/Eyes/Place.outputs:out>
            float2 inputs:in2.connect = </Root/Eyes/Eye.outputs:out>
            float2 outputs:out
        }
        def Shader "Picture"
        {
            uniform token info:id = "ND_image_color3"
            asset inputs:file.connect = </Root/Eyes.inputs:picture>
            float2 inputs:texcoord.connect = </Root/Eyes/Sum.outputs:out>
            string inputs:uaddressmode = "clamp"
            string inputs:vaddressmode = "clamp"
            color3f outputs:out
        }
        def Shader "Surface"
        {
            uniform token info:id = "ND_realitykit_unlit_surfaceshader"
            bool inputs:applyPostProcessToneMap = 0
            color3f inputs:color.connect = </Root/Eyes/Picture.outputs:out>
            token outputs:out
        }
    }
}
"""
