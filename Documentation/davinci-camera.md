# Camera on davinci (Xiaomi Mi 9T, SM7150)

The Mi 9T has four cameras (48 MP main, 8 MP telephoto, 13 MP ultra-wide, 20 MP pop-up front).
The SM7150 camera driver in `drivers/board/camera.c` includes their sensor chips
(`IMX582`, `OV8856`, `S5K3L6`, `S5K3T2` and the earlier sensors), RPMh rail supplies, the front
pop-up motor (`drivers/board/cammotor.c`, `cammotor=1`) and a sensor-table tool
(`components/camera/tools/camsensor_v1.py`).

## State

- **Mainline/pmOS**: all four cameras work and take pictures.
- **XNU**: the camera path is **not working**. `cam=3` (CSID test pattern through RPE-lite/IFE
  into DDR) hangs core 0 on SM7150 when the WM0 write master is started; this DMA hang is
  unsolved. Consequently Camera.app has no kernel camera to use on Darwin.
- `cam=1`/`cam=2` (look/power/ID probe) and the pop-up motor driver are implemented for
  bring-up. Never read CAMNOC `0x42000` or `0xac42000` through `/dev/mem` while a camera stream
  is active.
- Camera-specific debug/tuning arguments are listed in [boot-args.md](boot-args.md)
  (`cam=`, `cam_mode=`, `cam_stream=`, `cam_tpg_stage=`, `cam_smmu_*`, `cammotor=`).

## Next steps

Solve the SM7150 WM0 DMA write path (or use the lite VFE/CSID path without the hanging write
master), bring up `cam=4`/`cam=5` on XNU, then wire the Darwin capture stack as on alioth.
