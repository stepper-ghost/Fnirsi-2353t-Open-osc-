#include "openosc/ui/scope/options.hpp"
#include "openosc/acquisition/timebases.hpp"
#include "openosc/ui/scope/math_scale.hpp"
#include <algorithm>
#include <cmath>
#include <iterator>

namespace openosc::plot {
bool Options::valid() const {
    if (unsigned(mode) > 3 || unsigned(style) > 2 || unsigned(grid) > 3 || unsigned(math) > 2 || !spectrum.valid() || !counter.valid() ||
        unsigned(reduction)>2 || unsigned(interpolation)>2 || !zoom || !zoomOut ||
        zoom > MaximumZoom || panPpb < -PanFull || panPpb > PanFull ||
        (persistenceMs > 10000 && persistenceMs!=InfinitePersistence) ||
        (!FinitePersistence && persistenceMs && persistenceMs != InfinitePersistence) ||
        !averaging || averaging > 64 || (averaging & (averaging - 1)) || gridBrightness > Brightness::Full ||
        (heldTimebaseNs && std::find(std::begin(scope::Timebases::Values), std::end(scope::Timebases::Values),
                                     heldTimebaseNs) == std::end(scope::Timebases::Values)))
        return false;
    for (const auto &c : channels)
        if (c.positionPermille < -1000 || c.positionPermille > 2000 || c.gainPercent < 1 ||
            c.gainPercent > 6400 || c.width < 1 || c.width > 3 ||
            !std::isfinite(c.heldMillivoltsAtTip) || c.heldMillivoltsAtTip < 0 || unsigned(c.grade) > 2 ||
            (!FinitePersistence && c.graded()) ||
            (c.gradeColor != ChannelOptions::InheritColor && c.gradeColor >= 16) ||
            c.densityDuration >= DensityDuration::Count ||
            c.brightness < Brightness::LowestTrace || c.brightness > Brightness::Full)
            return false;
    const auto &c = cursors;
    return c.xA <= 1000 && c.xB <= 1000 && c.yA <= 1000 && c.yB <= 1000 && c.channel < 2 &&
           mathView.positionPermille >= -1000 && mathView.positionPermille <= 2000 &&
           mathView.gainPercent >= MathView::MinimumGain && mathView.gainPercent <= MathView::MaximumGain &&
           mathView.scaleStep <= MathScale::Count;
}
void Options::restoreHeldView(const Options &saved) {
    zoom = saved.zoom; zoomOut = saved.zoomOut; panPpb = saved.panPpb; heldTimebaseNs = saved.heldTimebaseNs;
    centerHeldTrigger = saved.centerHeldTrigger;
    mathView.positionPermille = saved.mathView.positionPermille;
    mathView.gainPercent = saved.mathView.gainPercent;
    mathView.scaleStep = saved.mathView.scaleStep;
    for (unsigned c = 0; c < 2; ++c) {
        channels[c].gainPercent = saved.channels[c].gainPercent;
        channels[c].positionPermille = saved.channels[c].positionPermille;
        channels[c].heldMillivoltsAtTip = saved.channels[c].heldMillivoltsAtTip;
    }
}
bool Options::sameTransform(const Options &b) const {
    if (mode != b.mode || zoom != b.zoom || zoomOut != b.zoomOut || panPpb != b.panPpb || heldTimebaseNs != b.heldTimebaseNs ||
        lockTrigger != b.lockTrigger || centerHeldTrigger != b.centerHeldTrigger || usesSquareGrid() != b.usesSquareGrid() ||
        averaging != b.averaging || math != b.math || !(mathView == b.mathView) ||
        reduction != b.reduction || interpolation != b.interpolation || !spectrum.same(b.spectrum))
        return false;
    for (unsigned i = 0; i < 2; ++i) {
        const auto &x = channels[i];
        const auto &y = b.channels[i];
        if (x.positionPermille != y.positionPermille || x.gainPercent != y.gainPercent ||
            x.invert != y.invert || x.visible != y.visible || x.heldMillivoltsAtTip != y.heldMillivoltsAtTip ||
            x.graded() != y.graded())
            return false;
    }
    return true;
}
} // namespace openosc::plot
