#ifndef PRODUCTION_LINE_CONTROL__OUTFEED_STOP_STATE_HPP_
#define PRODUCTION_LINE_CONTROL__OUTFEED_STOP_STATE_HPP_

#include <cstddef>

namespace production_line_control
{

class OutfeedStopState
{
public:
  bool observe(
    const bool detected,
    const std::size_t required_frames = 3U)
  {
    if (triggered_) {
      return false;
    }

    if (!detected) {
      detected_frames_ = 0U;
      return false;
    }

    ++detected_frames_;

    if (detected_frames_ < required_frames) {
      return false;
    }

    triggered_ = true;
    return true;
  }

  void reset()
  {
    detected_frames_ = 0U;
    triggered_ = false;
  }

  bool triggered() const
  {
    return triggered_;
  }

  std::size_t detectedFrames() const
  {
    return detected_frames_;
  }

private:
  std::size_t detected_frames_{0U};
  bool triggered_{false};
};

}  // namespace production_line_control

#endif  // PRODUCTION_LINE_CONTROL__OUTFEED_STOP_STATE_HPP_
