# press a button, set a number (Name=1.5) or a text (Name:=AAAA) on tenderlift-guard over the native API
import asyncio, sys, yaml
from aioesphomeapi import APIClient
async def main():
    key = yaml.safe_load(open('/config/esphome/secrets.yaml'))['api_encryption_key']
    c = APIClient('tenderlift-guard.local', 6053, None, noise_psk=key)
    await c.connect(login=True)
    ents, _ = await c.list_entities_services()
    by = {e.name: e for e in ents}
    for arg in sys.argv[1:]:
        if ':=' in arg:
            n, v = arg.split(':='); c.text_command(by[n].key, v)
        elif '=' in arg:
            n, v = arg.split('='); c.number_command(by[n].key, float(v))
        else:
            c.button_command(by[arg].key)
        await asyncio.sleep(0.3)
    await c.disconnect()
asyncio.run(main())
