"""Build the additional LCD-4.3 diagnostic profiles from product.json."""
import json
import os
import re
from pathlib import Path, PurePosixPath

ROOT = Path(__file__).resolve().parents[2]
PRODUCT = json.loads((ROOT / ".github/product.json").read_text(encoding="utf-8"))
EXAMPLES_ROOT = PurePosixPath("examples/esp-idf")
DEFAULT_IDF_VERSIONS = PRODUCT["esp_idf"]["versions"]
RGB888_EXAMPLES = {
    "07_Displaycolorbar",
    "08_lvgl_demo_v9",
    "09_video_lcd_display",
    "10_mp4_player",
    "11_esp_brookesia_phone",
    "12_usb_extend_screen",
}


def list_examples(repo_root: Path = ROOT) -> list[str]:
    return sorted(
        p.relative_to(repo_root).as_posix() for p in (repo_root / EXAMPLES_ROOT).iterdir()
        if (p / "CMakeLists.txt").is_file() and (p / "main").is_dir()
    )


def variants_for_example(example: str) -> tuple[tuple[str, str], ...]:
    name = PurePosixPath(example).name
    rev3_defaults = "../../common/profiles/rev3_x.defaults"
    variants: list[tuple[str, str]] = [("default", rev3_defaults)]
    if name == "06_I2SCodec":
        variants.append(("echo", f"{rev3_defaults};../../common/profiles/i2s_echo.defaults"))
    if name in RGB888_EXAMPLES:
        overlay = "usb_rgb888.defaults" if name == "12_usb_extend_screen" else "rgb888.defaults"
        variants.append(("rgb888", f"{rev3_defaults};../../common/profiles/{overlay}"))
    if name == "12_usb_extend_screen":
        variants.append(("minimal", f"{rev3_defaults};../../common/profiles/usb_minimal.defaults"))
    return tuple(variants)


def build_matrix(selected: list[str] | tuple[str, ...]) -> dict[str, list[dict[str, str]]]:
    include: list[dict[str, str]] = []
    for example in selected:
        for idf_version in DEFAULT_IDF_VERSIONS:
            for variant, sdkconfig_defaults in variants_for_example(example):
                slug = re.sub(r"[^a-z0-9]+", "-", PurePosixPath(example).name.lower()).strip("-")
                include.append(
                    {
                        "example": example,
                        "idf_version": idf_version,
                        "variant": variant,
                        "sdkconfig_defaults": sdkconfig_defaults,
                        "artifact_name": f"firmware-esp-idf-{slug}-{idf_version}-{variant}",
                    }
                )
    return {"include": include}


if __name__ == "__main__":
    rows = build_matrix(list_examples())["include"]
    mode = os.getenv("PROFILE", "variants")
    if mode == "variants":
        rows = [row for row in rows if row["variant"] != "default"]
    elif mode == "ai":
        row = next(item.copy() for item in rows if item["example"].endswith("/11_esp_brookesia_phone"))
        row.update(variant="ai", sdkconfig_defaults=row["sdkconfig_defaults"] + ";../../common/profiles/brookesia_ai.defaults",
                   artifact_name=row["artifact_name"].removesuffix("-default") + "-ai")
        rows = [row]
    elif mode != "all":
        raise ValueError("unknown diagnostic profile")
    with open(os.environ["GITHUB_OUTPUT"], "a", encoding="utf-8") as out:
        print("matrix=" + json.dumps({"include": rows}), file=out)
        print("board=" + PRODUCT["board_manager"]["board"], file=out)
        print("target=" + PRODUCT["target"], file=out)
