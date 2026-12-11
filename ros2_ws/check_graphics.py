from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
import carb
print('APP_VULKAN',carb.settings.get_settings().get('/app/vulkan'),flush=True)
app.close()
