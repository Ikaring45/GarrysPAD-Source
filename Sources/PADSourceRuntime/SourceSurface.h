// Bind Source Clip2D.cpp to frame-local buffers. Its original scratch
// vectors and scissor state were shared by every paint call on one thread.
namespace pad_surface {
using Vector2D = PADUV;
namespace vgui { using Vertex_t = PADSurfaceVertex; }
static inline void Vector2DLerp(const PADUV& a,const PADUV& b,float t,PADUV& out) {
    out = {a.x+(b.x-a.x)*t,a.y+(b.y-a.y)*t};
}
struct Rect { float left,top,right,bottom; };
struct Scissor { Rect g_ScissorRect; };
// Each half-space can generate at most N intersections from N edges.
// Including translated inputs, four passes need at most 16*N records.
enum { limit = 64, storage = limit*16 };
template<class T> struct CUtlVector {
    T values[storage];
    void EnsureCount(int) {}
    int Count() const { return storage; }
    T *Base() { return values; }
    T& operator[](int i) { return values[i]; }
};
struct Context : Scissor {
    enum { g_bScissor=true, g_bFullScreenScissor=false };
#include "Private/VGUIClip.inc"
};
}

int PADClipSurface(const PADSurfaceVertex *input,int count,float left,float top,
                   float right,float bottom,PADSurfaceVertex *output,int capacity) {
    using namespace pad_surface;
    if (!input || !output || count<2 || count>limit || capacity<2 || !(left<right && top<bottom)) return 0;
    Context ctx;
    ctx.g_ScissorRect = {left,top,right,bottom};
    if (count==2) return ctx.ClipLine(input,output) ? 2 : 0;
    Context::ScreenClipState_t state;
    PADSurfaceVertex in[limit], **result=nullptr;
    for(int i=0;i<count;i++) in[i]=input[i];
    int size=ctx.ClipPolygon(state,count,in,0,0,&result);
    if(size>capacity) return -1;
    for(int i=0;i<size;i++) output[i]=*result[i];
    return size;
}
