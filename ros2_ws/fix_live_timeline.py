"""Run in Isaac Script Editor to repair the current scene without restarting."""
import omni.timeline
import omni.usd
timeline = omni.timeline.get_timeline_interface()
timeline.stop()
stage = omni.usd.get_context().get_stage()
stage.SetStartTimeCode(0)
stage.SetEndTimeCode(60 * 86400)
stage.SetTimeCodesPerSecond(60)
stage.SetFramesPerSecond(60)
timeline.set_end_time(86400.0)
timeline.set_looping(False)
timeline.set_current_time(0.0)
print('Timeline repaired: 24 hours, looping disabled. Press Play.')
