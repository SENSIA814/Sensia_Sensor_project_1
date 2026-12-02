"""Read the EEPROM and attached sensors of the selected OAK. No flash writes."""
import argparse
import json


def inspect(mxid):
    import depthai as dai

    devices = [d for d in dai.Device.getAllAvailableDevices()
               if mxid is None or d.getMxId() == mxid]
    if len(devices) != 1:
        raise RuntimeError("Expected one available OAK for probe; select its exact MXID")
    with dai.Device(devices[0]) as dev:
        eeprom = dev.readCalibration().getEepromData()
        sensors = {s.socket.name: {"sensor": s.sensorName, "width": s.width, "height": s.height}
                   for s in dev.getConnectedCameraFeatures()}
        return {"mxid": dev.getDeviceInfo().getMxId(), "product": dev.getProductName(),
                "model": dev.getDeviceName(), "eeprom_product": eeprom.productName,
                "board": eeprom.boardName, "revision": eeprom.boardRev,
                "usb": dev.getUsbSpeed().name, "imu": dev.getConnectedIMU(),
                "cameras": sensors, "ir_drivers": dev.getIrDrivers(), "sdk": dai.__version__}


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--mxid")
    print(json.dumps(inspect(parser.parse_args().mxid), indent=2))
