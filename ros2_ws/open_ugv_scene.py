import asyncio
import omni.usd

async def open_scene():
    import omni.usd
    # Inspector has a confirmed 5.1 bug that invalidates articulation tensor views.
    import carb
    try:
        import omni.physxsupportui.bindings._physxSupportUi as support
        carb.settings.get_settings().set_bool(support.SETTINGS_PHYSICS_INSPECTOR_ENABLED, False)
    except ModuleNotFoundError:
        pass  # Inspector extension is not loaded in this experience.
    success, error = await omni.usd.get_context().open_stage_async(
        'C:/isaacsim/assets/trees/forest_ugv_ros_fixed.usdc')
    if not success:
        raise RuntimeError(error)
    import omni.timeline
    timeline = omni.timeline.get_timeline_interface()
    timeline.set_end_time(86400.0)
    timeline.set_looping(False)
    from omni.kit.viewport.utility import get_active_viewport
    viewport=get_active_viewport()
    if viewport:
        viewport.set_active_camera('/World/Overview')
    print('UGV scene opened. Press Play, then check /ugv/joint_states.')

asyncio.ensure_future(open_scene())
