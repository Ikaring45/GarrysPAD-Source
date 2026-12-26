// Isolated view of one leaf; no mutable engine globals are shared between frames.
namespace {
namespace scene {
struct mleafambientindex_t { unsigned short ambientSampleCount,firstAmbientSample; };
struct mleafambientlighting_t {
    struct { ColorRGBExp32 m_Color[6]; } cube;
    unsigned char x,y,z,pad;
};
static_assert(sizeof(mleafambientlighting_t)==28, "BSP ambient layout");
struct mleaf_t { Vector m_vecCenter,m_vecHalfDiagonal; };
struct AmbientBrush {
    mleafambientindex_t *m_pLeafAmbient;
    mleafambientlighting_t *m_pAmbientSamples;
    mleaf_t *leafs;
};
struct AmbientContext {
    struct { AmbientBrush *worldbrush; } host_state;
#include "Private/Ambient.inc"
};
} // scene
}
int PADLeafAmbient(const unsigned char *bytes, int byteCount, PADVec3 mins, PADVec3 maxs,
                   PADVec3 point, PADVec3 *sixColors) {
    if(!bytes || !sixColors || byteCount<28 || byteCount%28 || byteCount>256*28 ||
       !Vector(point).IsValid() || !Vector(mins).IsValid() || !Vector(maxs).IsValid()) return 0;
    scene::mleafambientindex_t index{static_cast<unsigned short>(byteCount/28),0};
    scene::mleafambientlighting_t samples[256];
    __builtin_memcpy(samples,bytes,byteCount);
    scene::mleaf_t leaf{(Vector(maxs)+Vector(mins))*.5f,(Vector(maxs)-Vector(mins))*.5f};
    scene::AmbientBrush brush{&index,samples,&leaf};
    scene::AmbientContext context{{&brush}};
    Vector out[6];
    context.Mod_LeafAmbientColorAtPos(out,point,0);
    for(int i=0;i<6;++i) {
        if(!out[i].IsValid()) return 0;
        sixColors[i]=out[i];
    }
    return 1;
}
