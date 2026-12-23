"""Use the selected board's audio devices without linking the video stack."""
from pathlib import Path
import shutil
import subprocess
import sys

import yaml


def generate(destination: Path) -> None:
    project = Path(__file__).resolve().parent
    metadata = project / "components/gen_bmgr_codes/gen_board_metadata.yaml"
    selected = yaml.safe_load(metadata.read_text(encoding="utf-8"))
    board = selected["board"]
    if board != "esp32_p4_wifi6_touch_lcd_4_3" or selected["chip"] != "esp32p4":
        raise ValueError("Select the ESP32-P4-WIFI6-Touch-LCD-4.3 board first")

    managed = project / "managed_components"
    source = managed / "waveshare__waveshare_boards/boards" / board
    target = destination / "boards" / board
    target.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(source / "board_info.yaml", target / "board_info.yaml")

    codecs = {"audio_dac", "audio_adc"}
    buses = {name for codec in codecs for name in selected["devices"][codec]["peripherals"]}
    for section, names in (("devices", codecs), ("peripherals", buses)):
        filename = f"board_{section}.yaml"
        data = yaml.safe_load((source / filename).read_text(encoding="utf-8"))
        entries = [item for item in data[section] if item["name"] in names]
        if {item["name"] for item in entries} != names:
            raise ValueError(f"Incomplete {section} for the selected codecs")
        (target / filename).write_text(yaml.safe_dump({section: entries}, sort_keys=False), encoding="utf-8")

    # Keep the audio support flag, excluding unrelated display, camera and filesystem defaults.
    defaults = (source / "sdkconfig.defaults.board").read_text(encoding="utf-8")
    audio = [line for line in defaults.splitlines() if line.startswith(("CONFIG_CODEC_", "CONFIG_ESP_BOARD_DEV_AUDIO_"))]
    (target / "sdkconfig.defaults.board").write_text("\n".join(audio) + "\n", encoding="utf-8")
    generator = managed / "espressif__esp_board_manager/gen_bmgr_config_codes.py"
    subprocess.run([sys.executable, str(generator), "--project-dir", str(destination),
                    "--board", str(target)], check=True)


if __name__ == "__main__":
    generate(Path(sys.argv[1]))
