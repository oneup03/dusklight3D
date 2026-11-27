#ifndef J2DORTHOGRAPH_H
#define J2DORTHOGRAPH_H

#include "JSystem/J2DGraph/J2DGrafContext.h"

/**
 * @ingroup jsystem-j2d
 * 
 */
class J2DOrthoGraph : public J2DGrafContext {
public:
    J2DOrthoGraph();
    J2DOrthoGraph(f32 x, f32 y, f32 width, f32 height, f32 far, f32 near);
    void setOrtho(JGeometry::TBox2<f32> const& bounds, f32 far, f32 near);
    void scissorBounds(JGeometry::TBox2<f32>*, JGeometry::TBox2<f32> const*);

    virtual ~J2DOrthoGraph() {}
    virtual void setPort();
    virtual s32 getGrafType() const { return 1; }
    virtual void setLookat();

    f32 getWidthPower() { return mBounds.getWidth() / mOrtho.getWidth(); }
    f32 getHeightPower() { return mBounds.getHeight() / mOrtho.getHeight(); }

    const JGeometry::TBox2<f32>* getOrtho() const { return &mOrtho; }
    void setOrtho(f32 x, f32 y, f32 width, f32 height, f32 far, f32 near) {
        setOrtho(JGeometry::TBox2<f32>(x, y, x + width, y + height), far, near);
    }

#if TARGET_PC
    // Single-pass stereo HUD depth (dusk::stereo::hud_stereo_shift): the right
    // eye's NDC x offset, re-applied with GXSetStereoShift(0, offset) after
    // every GXSetProjection this port issues in setPort(). It stands in for the
    // per-eye shift two-pass bakes into the ortho bounds, so it follows the
    // bounds' lifetime exactly: setOrtho() clears it (a port re-ortho'd without
    // the HUD shift loses it, just as its bounds would), and it is set after
    // setOrtho() at the sites that shift the bounds. 0 = no override, which is
    // all it ever is outside a single-pass frame.
    void setStereoShiftX(f32 offset) { mStereoShiftX = offset; }
    f32 getStereoShiftX() const { return mStereoShiftX; }
#endif

private:
    /* 0xBC */ JGeometry::TBox2<f32> mOrtho;
    /* 0xCC */ f32 mNear;
    /* 0xD0 */ f32 mFar;
#if TARGET_PC
    f32 mStereoShiftX = 0.0f;
#endif
};

void J2DDrawLine(f32 x1, f32 y1, f32 x2, f32 y2, JUtility::TColor color,
                 int line_width);
void J2DFillBox(f32 x, f32 y, f32 width, f32 height, JUtility::TColor color);
void J2DFillBox(JGeometry::TBox2<f32> const& box, JUtility::TColor color);
void J2DDrawFrame(f32 x, f32 y, f32 width, f32 height, JUtility::TColor color, u8 line_width);
void J2DDrawFrame(JGeometry::TBox2<f32> const& box, JUtility::TColor color, u8 line_width);

#endif /* J2DORTHOGRAPH_H */
