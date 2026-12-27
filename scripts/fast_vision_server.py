"""Local CUDA Fast-Vision sidecar combining open-vocabulary YOLO-World + CLIP Semantic Value Map."""

from __future__ import annotations

import argparse
import base64
import json
import logging
import math
import os
import re
import socket
import sys
import threading
import time
import urllib.parse
from collections.abc import Sequence
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import cv2
import numpy as np

logger = logging.getLogger("fast_vision_server")

_MAX_YW_CLASSES = 24
_YW_TGT_TOPK = 128
_YW_LM_TOPK = 192
_SIGLIP_GRAPH_BATCHES: tuple[int, ...] = (1, 2, 4, 6, 8, 10, 12, 16, 20, 24)
_CLIP_GRAPH_BATCHES: tuple[int, ...] = (1, 2, 4, 6, 8, 12, 16, 24, 32, 40)
_MAX_LM_VERIFY = 6
_PROMPT_TEMPLATES: tuple[str, ...] = (
    "{p}",
    "a photo of {p}",
    "a close-up photo of {p}",
    "a 3D rendering of {p}",
    "an indoor view of {p}",
    "a clear view of {p}",
    "a cropped image of {p}",
    "a scene showing {p}",
)
_LM_BG_NEGS: tuple[str, ...] = (
    "an empty wall",
    "wooden or tiled floor",
    "a hallway corner",
    "a window",
    "a closed door",
    "cardboard boxes on a wooden pallet",
    "a simple outdoor wooden park bench",
)
_MED_TILES: tuple[tuple[int, int, int, int], ...] = (
    (0, 0, 240, 250),
    (130, 0, 370, 250),
    (270, 0, 510, 250),
    (400, 0, 640, 250),
    (0, 170, 240, 440),
    (130, 170, 370, 440),
    (270, 170, 510, 440),
    (400, 170, 640, 440),
)
# OpenCV hue bounds (inclusive, red wraps), minimum saturation and value.
_CHROMATIC_COLORS = {
    "red": (165, 10, 75, 45),
    "orange": (8, 22, 75, 55),
    "yellow": (19, 38, 70, 60),
    "green": (39, 88, 55, 40),
    "blue": (92, 135, 55, 35),
}

_COLOR_TERMS: tuple[tuple[tuple[str, ...], str], ...] = (
    (("橙", "橘", "orange"), "orange"),
    (("蓝", "blue"), "blue"),
    (("黄", "yellow", "gold"), "yellow"),
    (("红", "red"), "red"),
    (("绿", "green"), "green"),
    (("白", "white"), "white"),
    (("黑", "black"), "black"),
    (("灰", "gray", "grey"), "gray"),
    (("棕", "褐", "brown"), "brown"),
)

_CATEGORY_TERMS: tuple[tuple[tuple[str, ...], str, tuple[str, ...]], ...] = (
    (("集装箱", "货柜", "shipping container", "container"), "shipping container", ("shipping container", "cargo container", "container")),
    (("桶", "油桶", "barrel", "drum"), "cylindrical barrel", ("barrel", "drum")),
    (("木箱", "板条箱", "货箱", "crate"), "wooden crate", ("crate", "wooden box", "box")),
    (("绿植", "盆栽", "植物", "花盆", "potted plant", "houseplant", "plant"), "potted plant", ("potted plant", "houseplant", "plant")),
    (("电视柜", "tv stand", "tv cabinet"), "tv stand", ("tv stand", "media console", "cabinet")),
    (("电视", "television", "tv", "monitor"), "television", ("television", "tv", "monitor")),
    (("洗手池", "水槽", "水池", "sink"), "sink", ("sink", "kitchen sink", "bathroom sink", "pedestal sink", "washbasin", "faucet")),
    (("马桶", "坐便器", "toilet"), "toilet", ("toilet",)),
    (("浴缸", "bathtub", "bath tub"), "bathtub", ("bathtub", "tub")),
    (("单人沙发", "扶手椅", "armchair"), "armchair", ("armchair", "lounge chair", "accent chair", "recliner")),
    (("沙发", "sofa", "couch"), "sofa", ("sofa", "couch")),
    (("台灯", "desk lamp", "table lamp"), "desk lamp", ("desk lamp", "table lamp", "bedside lamp", "lamp")),
    (("落地灯", "floor lamp", "standing lamp"), "floor lamp", ("floor lamp", "standing lamp")),
    (("垃圾桶", "garbage can", "trash can", "trash bin", "wastebasket"), "garbage can", ("trash can", "garbage can", "wastebasket", "bin")),
    (("咖啡机", "coffee machine", "coffee maker", "espresso machine"), "coffee machine", ("coffee maker", "coffee machine", "appliance")),
    (("微波炉", "microwave"), "microwave", ("microwave", "oven")),
    (("烤面包机", "面包机", "toaster"), "toaster", ("toaster", "bread toaster", "pop-up toaster", "kitchen toaster")),
    (("操作台", "料理台", "kitchen counter", "countertop"), "countertop", ("countertop", "kitchen counter", "counter")),
    (("梳妆台", "斗柜", "衣柜", "dresser", "chest of drawers"), "dresser", ("dresser", "chest of drawers", "cabinet")),
    (("边桌", "茶几", "床头柜", "side table", "coffee table", "nightstand", "end table"), "side table", ("side table", "coffee table", "nightstand", "table")),
    (("餐桌", "dining table"), "dining table", ("dining table", "table")),
    (("笔记本", "笔记本电脑", "laptop", "notebook computer"), "laptop", ("laptop", "notebook computer", "open laptop", "computer")),
    (("画", "挂画", "油画", "painting", "framed art", "picture"), "framed painting", ("painting", "picture", "wall art")),
    (("花瓶", "vase"), "vase", ("vase", "ceramic vase", "glass vase", "flower vase")),
    (("镜子", "mirror"), "mirror", ("mirror",)),
    (("枕头", "靠垫", "pillow"), "pillow", ("pillow", "cushion")),
    (("书架", "置物架", "shelving unit", "bookshelf", "bookcase"), "shelving unit", ("shelving unit", "bookshelf", "shelf")),
    (("书", "book"), "book", ("book",)),
    (("马克杯", "水杯", "mug"), "mug", ("mug", "cup")),
    (("碗", "bowl"), "bowl", ("bowl",)),
    (("椅子", "座椅", "chair", "stool"), "chair", ("chair", "armchair", "stool")),
    (("书桌", "办公桌", "desk"), "desk", ("desk", "office desk", "table")),
    (("桌子", "table"), "table", ("table", "dining table", "desk")),
    (("冰箱", "refrigerator", "fridge"), "refrigerator", ("refrigerator",)),
    (("床", "bed"), "bed", ("bed",)),
    (("人", "行人", "person", "human"), "person", ("person",)),
    (("瓶", "水瓶", "bottle"), "bottle", ("bottle",)),
    (("门", "door"), "door", ("door",)),
    (("工具车", "工具柜", "tool cart", "rolling cart", "cart"), "tool cart", ("tool cart", "rolling cart", "cart", "cabinet")),
    (("服务器机柜", "机柜", "server rack"), "server rack", ("server rack", "server cabinet", "cabinet")),
    (("货架", "储物架", "storage rack", "warehouse rack", "shelf", "rack"), "storage rack", ("storage rack", "shelf", "rack")),
    (("工作台", "实验台", "workbench", "workstation"), "workbench", ("workbench", "counter", "table", "desk")),
    (("三坐标", "测量机", "cmm machine", "metrology"), "cmm machine", ("cmm machine", "gantry machine", "industrial machine", "machine")),
    (("机床", "数控机床", "cnc machine", "machining center"), "cnc machine", ("cnc machine", "industrial machine", "machine")),
    (("叉车", "forklift"), "forklift", ("forklift", "lift truck", "industrial truck")),
    (("配电柜", "开关柜", "高压柜", "electrical cabinet", "switchgear"), "electrical cabinet", ("electrical cabinet", "control cabinet", "cabinet", "panel")),
    (("充电桩", "充电站", "charging station", "charger"), "charging station", ("charging station", "ev charger", "kiosk")),
    (("传送带", "流水线", "conveyor belt", "conveyor"), "conveyor belt", ("conveyor belt", "conveyor", "assembly line")),
    (("灭火器", "消防灭火器", "fire extinguisher", "extinguisher"), "fire extinguisher", ("fire extinguisher", "extinguisher", "red cylinder")),
    (("售货机", "自动售货机", "vending machine"), "vending machine", ("vending machine", "snack machine", "kiosk")),
    (("栈板", "托盘", "pallet"), "pallet", ("pallet", "wooden pallet", "crate")),
    (("楼梯", "staircase", "stairs"), "staircase", ("staircase", "stairs", "metal stairs")),
    (("卡车", "货车", "delivery truck", "truck"), "delivery truck", ("delivery truck", "truck")),
    (("汽车", "轿车", "parked car", "car"), "parked car", ("car", "vehicle")),
    (("自行车", "单车", "bicycle", "bike"), "bicycle", ("bicycle", "bike")),
    (("机器", "设备", "machine", "equipment"), "industrial machine", ("machine", "cabinet")),
    (("急救箱", "医药箱", "医疗箱", "first aid", "first aid kit", "medical kit", "medicine box"), "first aid kit", ("first aid kit", "medical box", "medicine box", "white box")),
    (("安全锥", "路锥", "交通锥", "锥桶", "雪糕筒", "traffic cone", "safety cone", "orange cone", "cone"), "traffic cone", ("traffic cone", "safety cone", "orange cone", "cone")),
    (("双肩包", "背包", "书包", "backpack", "rucksack", "daypack"), "backpack", ("backpack", "rucksack", "daypack", "bag")),
    (("安全帽", "头盔", "工程帽", "hard hat", "safety helmet", "construction helmet", "helmet"), "hard hat", ("hard hat", "safety helmet", "yellow helmet", "helmet")),
    (("绕线盘", "电缆盘", "接线盘", "cable reel", "cable drum", "extension reel"), "cable reel", ("cable reel", "cable spool", "reel")),
    (("小心地滑", "警示牌", "地滑牌", "wet floor sign", "warning sign"), "wet floor sign", ("wet floor sign", "yellow sign", "warning sign")),
    (("咖啡车", "咖啡机", "coffee cart", "coffee machine", "espresso machine"), "coffee cart", ("coffee cart", "coffee machine", "cart")),
    (("工具箱", "金属工具箱", "tool chest", "toolbox", "tool box"), "tool chest", ("tool chest", "toolbox", "tool cabinet", "cabinet")),
    (("工具车", "utility cart", "tool cart", "trolley"), "utility cart", ("utility cart", "cart", "trolley")),
    (("手推车", "拉车", "hand truck", "dolly"), "hand truck", ("hand truck", "dolly", "cart")),
    (("塑料箱", "周转箱", "整理箱", "plastic crate", "storage crate", "crate"), "plastic crate", ("plastic crate", "crate", "storage box")),
    (("热水壶", "电热水壶", "烧水壶", "水壶", "electric kettle", "kettle", "tea kettle"), "electric kettle", ("electric kettle", "kettle", "tea kettle", "water kettle")),
    (("保温杯", "保温瓶", "随行杯", "thermos", "vacuum flask", "insulated bottle", "water tumbler", "flask"), "thermos", ("thermos", "water bottle", "insulated bottle", "flask", "tumbler")),
    (("垃圾桶", "废纸篓", "waste bin", "trash can", "garbage bin"), "waste bin", ("trash can", "waste bin", "bin")),
    (("挂钟", "时钟", "wall clock", "clock"), "wall clock", ("wall clock", "clock")),
)

# Visually specific synonym prompts for small/occluded office targets.
_SYNONYM_PROMPTS: dict[str, tuple[str, ...]] = {
    "electric kettle": (
        "countertop electric water kettle",
        "cordless electric tea kettle with handle and spout",
    ),
    "thermos": (
        "insulated stainless steel thermos flask",
        "cylindrical vacuum thermos bottle",
    ),
    "first aid kit": (
        "white first aid medical kit box with red cross",
        "emergency medical first aid case",
    ),
    "fire extinguisher": (
        "red pressurized fire extinguisher with hose and nozzle",
        "cylindrical red emergency fire extinguisher",
    ),
    "laptop": (
        "open laptop computer with screen and keyboard",
        "portable notebook laptop computer",
    ),
    "backpack": (
        "fabric shoulder backpack with straps",
        "commuter daypack rucksack bag",
        "school backpack with front pocket",
        "black backpack with top handle",
    ),
    "traffic cone": (
        "orange plastic traffic safety cone with reflective stripes",
        "conical road safety cone",
    ),
    "tool chest": (
        "multi-drawer metal mechanic tool chest cabinet",
        "workshop metal toolbox with drawers",
    ),
    "hard hat": (
        "rigid industrial safety hard hat helmet",
        "construction protective hard hat",
    ),
    "wet floor sign": (
        "yellow folding A-frame wet floor caution sign",
    ),
    "cable reel": (
        "coiled electrical extension cable reel drum",
    ),
}

# Office-specific hard negatives paired with target categories that must exclude them.
_OFFICE_HARD_NEGATIVES: tuple[tuple[str, frozenset[str]], ...] = (
    ("an office chair", frozenset({"chair"})),
    ("a wooden desk", frozenset({"desk", "table", "dining table", "side table", "workbench", "countertop"})),
    ("a glass wall reflection", frozenset({"mirror", "door"})),
    ("a potted plant", frozenset({"potted plant"})),
    ("a conference table", frozenset({"table", "dining table", "desk", "side table", "workbench", "countertop"})),
    ("a cardboard box", frozenset({"wooden crate", "plastic crate", "shipping container", "pallet"})),
)

_SMALL_OBJECT_CATEGORIES: frozenset[str] = frozenset({
    "electric kettle",
    "thermos",
    "first aid kit",
    "fire extinguisher",
    "laptop",
    "backpack",
    "traffic cone",
    "tool chest",
    "hard hat",
    "wet floor sign",
    "cable reel",
    "desk lamp",
    "mug",
    "bowl",
    "bottle",
    "vase",
    "toaster",
    "book",
    "wall clock",
    "waste bin",
    "garbage can",
})

_SMALL_OBJECT_TOKENS: tuple[str, ...] = (
    "kettle",
    "thermos",
    "flask",
    "first aid",
    "extinguisher",
    "laptop",
    "backpack",
    "cone",
    "tool chest",
    "toolbox",
    "hard hat",
    "helmet",
    "stapler",
    "clipboard",
    "multimeter",
    "microscope",
    "mug",
    "tumbler",
    "bottle",
    "clock",
    "camera",
)

_TABLETOP_SUPPORT_LANDMARKS: frozenset[str] = frozenset({
    "desk",
    "conference table",
    "reception desk",
    "dining table",
    "table",
    "workbench",
    "counter",
    "countertop",
    "side table",
    "bookshelf",
    "shelf",
    "coffee cart",
})

_HUE_BUCKETS: tuple[tuple[str, tuple[tuple[int, int], ...]], ...] = (
    ("orange_red", ((0, 18), (165, 180))),
    ("yellow", ((19, 38),)),
    ("green", ((39, 85),)),
    ("blue_cyan", ((86, 135),)),
    ("purple", ((136, 164),)),
)

_COLOR_TO_HUE_BUCKET: dict[str, str] = {
    "orange": "orange_red",
    "red": "orange_red",
    "yellow": "yellow",
    "green": "green",
    "blue": "blue_cyan",
}

_DISTRACTOR_NEGATIVES: dict[str, tuple[str, ...]] = {
    "storage rack": (
        "a waist-high rolling tool cart with drawers",
        "a low wheeled tool cabinet",
        "a flat workbench",
        "a tall black computer server rack with glowing LED lights",
        "a white charging station pedestal",
    ),
    "server rack": (
        "an open orange warehouse pallet storage rack",
        "an industrial workbench",
        "a white electrical cabinet",
    ),
    "tool cart": (
        "a tall multi-tier warehouse storage rack",
        "an open pallet shelving unit",
        "a yellow warehouse forklift",
        "a flat workbench or counter",
    ),
    "forklift": (
        "a small rolling tool cart",
        "a stack of wooden pallets",
        "a server rack or electrical cabinet",
    ),
    "charging station": (
        "a red beverage vending machine full of bottles",
        "an industrial electrical cabinet with warning sign",
        "a black server rack",
    ),
    "vending machine": (
        "a white ev charging station pedestal",
        "an industrial electrical cabinet with a warning triangle",
        "a black server rack with green LED lights",
    ),
    "workbench": (
        "a long industrial conveyor belt carrying boxes",
        "a yellow rolling tool cart",
        "a wooden dining or picnic table",
    ),
    "conveyor belt": (
        "a wooden office desk or workbench",
        "a warehouse storage rack",
    ),
    "cylindrical barrel": (
        "a living room sofa or couch",
        "an upholstered armchair or chair",
        "a rectangular box or cabinet",
    ),
    "refrigerator": (
        "an industrial electrical cabinet with a warning triangle",
        "a black server rack with indicator lights",
        "a white charging station",
        "a wooden wardrobe or dresser",
        "a built-in under-counter kitchen dishwasher",
        "a kitchen oven or range stove",
    ),
    "electrical cabinet": (
        "a kitchen refrigerator",
        "a colorful beverage vending machine full of drink bottles",
        "a black server rack with green LED lights",
    ),
    "fire extinguisher": (
        "a large 200-liter industrial barrel drum",
        "an orange traffic cone",
        "a red tool chest or rolling cart",
        "a red thermos bottle",
        "a red office chair",
    ),
    "bicycle": (
        "a red fire extinguisher",
        "a rolling office chair",
        "a red tool chest or rolling cart",
        "a hand truck dolly",
    ),
    "shipping container": (
        "cardboard boxes on a wooden pallet",
        "a small wooden crate",
        "a storage cabinet",
    ),
    "sofa": (
        "a single-seat armchair",
        "a compact upholstered armchair or lounge chair",
        "a single-person cushioned club chair",
        "a dining chair",
        "a wooden picnic table",
    ),
    "armchair": (
        "a wide multi-seat sofa or couch",
        "a dining chair",
        "a wooden desk chair",
        "a bed mattress",
        "a wooden table",
    ),
    "television": (
        "a framed painting or wall art",
        "a laptop or small desktop monitor",
        "a bathroom mirror",
    ),
    "tv stand": ("a wall-mounted television screen", "a bed frame", "a tall bookshelf"),
    "potted plant": ("a table lamp or floor lamp", "a wooden side table", "a decorative ceramic vase"),
    "bed": ("a living room sofa or couch", "a white charging station", "a dining table"),
    "microwave": (
        "a television screen",
        "a desktop computer monitor",
        "an office printer",
        "a kitchen sink",
        "a small toaster",
        "a black server cabinet",
    ),
    "coffee machine": ("a microwave oven", "a table lamp", "a bottle or thermos"),
    "garbage can": (
        "a tied black plastic garbage bag on the floor",
        "a plastic trash bag",
        "a wooden stool or side table",
        "a potted plant",
        "a cardboard box",
    ),
    "laptop": (
        "a wall-mounted television",
        "a desktop computer monitor",
        "a closed book or notebook",
        "an empty flat desk",
        "a clipboard",
    ),
    "desk lamp": ("a potted houseplant", "a coffee maker"),
    "floor lamp": ("a potted plant", "a small desk lamp", "a coat rack"),
    "dresser": (
        "an open cubby bookshelf or shelving unit",
        "a small open cube storage shelf",
        "a bed frame",
        "a kitchen refrigerator",
        "a sofa",
    ),
    "dining table": ("a small coffee side table", "a bed mattress", "a kitchen countertop"),
    "side table": ("a large dining table", "an upholstered armchair", "a wooden stool"),
    "countertop": ("a free-standing dining table", "a bedroom dresser", "a bed"),
    "bathtub": ("a bathroom toilet bowl", "a pedestal bathroom sink", "a bed"),
    "sink": (
        "a white bathroom toilet bowl",
        "a bathroom toilet with tank",
    ),
    "framed painting": ("a black television screen", "a bathroom mirror"),
    "vase": ("a leafy green potted plant", "a table lamp", "a trash can"),
    "toaster": ("a microwave oven", "a coffee maker", "a tissue box"),
    "shelving unit": ("a closed wooden wardrobe", "a bedroom dresser", "a dining table"),
    "mirror": ("a wall television screen", "a framed landscape painting", "a window"),
    "first aid kit": (
        "an empty white wall",
        "a cardboard parcel box",
        "a desk monitor",
        "a white electrical panel",
        "a laptop computer",
        "a binder or notebook",
    ),
    "traffic cone": (
        "an orange chair",
        "a brown wooden table leg",
        "a potted plant",
        "a yellow wet floor sign",
        "a red fire extinguisher",
    ),
    "backpack": (
        "an office chair",
        "a cardboard box",
        "a black sofa cushion",
    ),
    "hard hat": (
        "a yellow traffic cone",
        "a yellow safety sign",
        "a ceiling light",
        "a bowl or lamp shade",
        "a yellow chair",
    ),
    "cable reel": ("a round chair base", "a trash can", "a metal cabinet"),
    "wet floor sign": ("an orange traffic cone", "a chair leg", "a bright floor reflection"),
    "coffee cart": ("an office desk", "a tool chest", "a bookshelf"),
    "tool chest": (
        "a kitchen counter",
        "an office pedestal cabinet",
        "a cardboard box",
        "a computer server rack",
        "a refrigerator",
    ),
    "electric kettle": (
        "a coffee mug or teacup",
        "a water bottle or thermos",
        "a coffee maker",
        "a desk lamp",
        "a trash can",
        "a ceramic vase",
    ),
    "thermos": (
        "a red fire extinguisher",
        "a large electric kettle",
        "a table lamp",
        "a ceramic vase",
        "a trash can",
        "a coffee mug",
    ),
    "hand truck": ("an office chair", "a glass door frame", "a potted plant"),
}

# Keep residential (0..5) and industrial (6..14) prefix order for domain normalization compatibility.
_ROOM_DESCRIPTIONS: tuple[tuple[str, str], ...] = (
    ("bathroom", "a photo of a bathroom"),
    ("bedroom", "a photo of a bedroom"),
    ("living_room", "a photo of a living room"),
    ("kitchen", "a photo of a kitchen"),
    ("dining", "a photo of a dining room"),
    ("office", "a photo of an office"),
    ("qc_lab", "a photo of a quality control lab"),
    ("electrical_room", "a photo of an electrical server room"),
    ("loading_dock", "a photo of a warehouse loading dock"),
    ("charging_bay", "a photo of an electric vehicle charging bay"),
    ("assembly_area", "a photo of a factory assembly line"),
    ("warehouse_racks", "a photo of a warehouse storage aisle"),
    ("machining_bay", "a photo of a CNC machining workshop"),
    ("workbench_area", "a photo of a factory workbench area"),
    ("exterior_yard", "a photo of an outdoor industrial yard"),
    ("showroom", "a photo of a robotics showroom with displays and robot exhibits"),
    ("lobby", "a photo of a corporate office lobby reception with sofas and turnstiles"),
    ("corridor", "a photo of a wide glass-walled office corridor"),
    (
        "grand_reception",
        "a photo of a corporate grand reception lobby with front desk, lounge sofas, potted plants, and turnstiles",
    ),
    (
        "horizon_boardroom",
        "a photo of an executive boardroom conference room with long conference table, projector screen, laptops, and tea service",
    ),
    (
        "atlas_meeting",
        "a photo of a small glass-walled office meeting room with conference table, chairs, whiteboard, and laptops",
    ),
    (
        "nova_meeting",
        "a photo of a modern team meeting room with conference table, office chairs, display screen, and thermoses",
    ),
    (
        "robotics_showroom",
        "a photo of a robotics exhibition showroom with robot exhibits, display stands, hard hats, and demo tools",
    ),
    (
        "south_boulevard",
        "a photo of a wide main corporate office hallway corridor with glass walls and security cameras",
    ),
    (
        "west_avenue",
        "a photo of a long glass-walled office side corridor connecting reception, cafe, and executive suites",
    ),
    (
        "east_avenue",
        "a photo of a long office corridor hallway with wall-mounted fire extinguisher, fire alarm, and glass doors",
    ),
    (
        "cafe_pantry",
        "a photo of an office cafe pantry breakroom with coffee cart, electric kettle, tea set, refrigerator, and sink",
    ),
    (
        "eng_bullpen",
        "a photo of an open-plan engineering office bullpen with rows of desks, laptops, desk lamps, chairs, and stationery",
    ),
    (
        "design_studio",
        "a photo of a hardware prototyping workshop design studio with workbenches, tool chests, multimeters, microscopes, and hard hats",
    ),
    (
        "north_boulevard",
        "a photo of a wide north office corridor hallway with safety traffic cones, floor signs, and glass partitions",
    ),
    (
        "ceo_suite",
        "a photo of a private executive CEO corner office with executive desk, leather sofa, desk lamp, books, and kettle",
    ),
    (
        "exec_library",
        "a photo of a quiet corporate executive reading library with wooden bookshelves, book sets, reading lamps, and study desks",
    ),
    (
        "server_room",
        "a photo of a data center server room with rows of black server racks, electrical power boxes, cable reels, and fire extinguisher",
    ),
    (
        "it_noc",
        "a photo of an IT network operations command center with multi-monitor desks, wall monitors, clipboards, and thermoses",
    ),
    (
        "mailroom_hub",
        "a photo of an office mailroom and print shipping hub with parcel boxes, hand truck dolly, plastic crates, printers, and supply carts",
    ),
)

_RESIDENTIAL_ROOMS: frozenset[str] = frozenset({
    "bathroom",
    "bedroom",
    "living_room",
    "kitchen",
    "dining",
    "office",
})

_OFFICE_3000M2_ROOMS: frozenset[str] = frozenset({
    "grand_reception",
    "horizon_boardroom",
    "atlas_meeting",
    "nova_meeting",
    "robotics_showroom",
    "south_boulevard",
    "west_avenue",
    "east_avenue",
    "cafe_pantry",
    "eng_bullpen",
    "design_studio",
    "north_boulevard",
    "ceo_suite",
    "exec_library",
    "server_room",
    "it_noc",
    "mailroom_hub",
})


def _room_domain(name: str) -> str:
    if name in _RESIDENTIAL_ROOMS:
        return "residential"
    if name in _OFFICE_3000M2_ROOMS:
        return "office_3000m2"
    return "industrial"


def _normalize_room_priors(room_names: Sequence[str], sims: Sequence[float]) -> dict[str, float]:
    """Zero-mean and rescale room similarities independently per domain."""
    priors: dict[str, float] = {}
    for domain in ("residential", "industrial", "office_3000m2"):
        group = [
            (name, float(sim))
            for name, sim in zip(room_names, sims)
            if _room_domain(name) == domain
        ]
        if not group:
            continue
        mean_s = sum(s for _name, s in group) / len(group)
        deltas = [s - mean_s for _name, s in group]
        max_abs = max((abs(d) for d in deltas), default=0.0)
        scale = min(12.0, 0.25 / max_abs) if max_abs >= 0.004 else 0.0
        for (name, _s), delta in zip(group, deltas):
            priors[name] = round(max(-0.25, min(0.25, delta * scale)), 4)
    return priors

_VALUE_NEG_PROMPTS: tuple[str, ...] = (
    "a blank wall or empty corner",
    "empty floor and hallway",
    "a closed dead end",
)

_LANDMARK_CLASSES: tuple[str, ...] = (
    "bed",
    "sofa",
    "chair",
    "dining table",
    "television",
    "toilet",
    "sink",
    "refrigerator",
    "microwave",
    "stove",
    "bathtub",
    "shower",
    "desk",
    "doorway",
)

_INDUSTRIAL_LANDMARK_CLASSES: tuple[str, ...] = (
    "tool cart",
    "storage rack",
    "workbench",
    "cnc machine",
    "industrial machine",
    "staircase",
    "safety fence",
    "doorway",
)

_CAMPUS_LANDMARK_CLASSES: tuple[str, ...] = (
    "tool cart",
    "storage rack",
    "workbench",
    "cnc machine",
    "cmm machine",
    "forklift",
    "server rack",
    "electrical cabinet",
    "charging station",
    "conveyor belt",
    "sofa",
    "desk",
    "refrigerator",
    "vending machine",
    "fire extinguisher",
    "doorway",
)

_OFFICE_3000M2_LANDMARK_CLASSES: tuple[str, ...] = (
    "reception desk",
    "sofa",
    "armchair",
    "desk",
    "office chair",
    "conference table",
    "glass door",
    "turnstile",
    "potted plant",
    "bookshelf",
    "coffee machine",
    "server rack",
    "printer",
    "fire extinguisher",
    "traffic cone",
    "tool cart",
    "trash can",
    "doorway",
)


def _decode_image_bytes(raw: bytes) -> np.ndarray:
    arr = np.frombuffer(raw, dtype=np.uint8)
    bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if bgr is None or bgr.size == 0:
        raise ValueError("invalid binary image payload")
    return bgr


def _decode_raw_bgr(raw: bytes, shape_hdr: str) -> np.ndarray:
    parts = [int(p.strip()) for p in str(shape_hdr or "").split(",") if p.strip()]
    if len(parts) != 3 or parts[0] <= 0 or parts[1] <= 0 or parts[2] != 3:
        raise ValueError(f"invalid X-Shape header: {shape_hdr!r}")
    h, w, c = parts
    expected = h * w * c
    if len(raw) != expected:
        raise ValueError(f"raw BGR payload size mismatch: {len(raw)} != {expected}")
    return np.frombuffer(raw, dtype=np.uint8).reshape((h, w, 3))


def _decode_image_b64(img_b64: str) -> np.ndarray:
    return _decode_image_bytes(base64.b64decode(img_b64))


def _load_vision_fn(name: str) -> Any | None:
    try:
        from kernels.perception.vision_core.loader import load_vision_fn
    except ImportError:
        src_dir = Path(__file__).resolve().parents[1] / "src"
        if str(src_dir) not in sys.path:
            sys.path.insert(0, str(src_dir))
        try:
            from kernels.perception.vision_core.loader import load_vision_fn
        except ImportError:
            return None
    return load_vision_fn(name, None)


def _article(word: str) -> str:
    return "an" if word[:1].lower() in "aeiou" else "a"


def _extract_color(instruction: str) -> str:
    text = str(instruction or "").strip()
    lower = text.lower()
    for aliases, eng in _COLOR_TERMS:
        if any(a in lower or a in text for a in aliases):
            return eng
    return ""


_CLAUSE_SPLIT_RE = re.compile(
    r"\s+(?:in(?:\s+the|\s+a|\s+an)?|on(?:\s+the|\s+a|\s+an)?|near(?:\s+the)?|next\s+to(?:\s+the)?|"
    r"by(?:\s+the)?|beside(?:\s+the)?|inside(?:\s+the)?|at(?:\s+the)?|under(?:\s+the)?)\s+.*$",
    re.IGNORECASE,
)


def _strip_query_prefixes(text: str) -> str:
    cleaned = re.sub(
        r"^(?:请|麻烦|帮我|能不能|可以|帮忙)?(?:帮我)?(?:找一下|找一找|找到|找|去|前往|搜一下|搜索|定位|看看)?",
        "",
        text.strip(),
    )
    cleaned = re.sub(
        r"^(?:please\s+)?(?:find|locate|look\s+for|search\s+for|go\s+to)\s+",
        "",
        cleaned.strip(),
        flags=re.IGNORECASE,
    )
    cleaned = re.sub(r"^(?:a|an|the)\s+", "", cleaned.strip(), flags=re.IGNORECASE)
    return cleaned.strip(" \t,.!?;:，。！？、")


def _extract_head_phrase(text: str) -> str:
    """Strip prefixes and trailing spatial/room clauses to recover the head noun phrase."""
    head = _strip_query_prefixes(text)
    stripped = _CLAUSE_SPLIT_RE.sub("", head).strip(" \t,.!?;:，。！？、")
    return stripped or head


def _build_clip_prompts(instruction: str) -> tuple[list[str], list[str], list[str]]:
    """Build open-vocabulary positive prompts, contrastive negatives, and YOLO-World classes."""
    text = str(instruction or "").strip()
    text_norm = text.replace("_", " ")
    lower = text_norm.lower()
    target_phrase = _strip_query_prefixes(text_norm).lower()
    head_phrase = _extract_head_phrase(text_norm).lower()
    color = _extract_color(head_phrase if head_phrase else text_norm)

    category = ""
    yw_classes: list[str] = []
    match_text = head_phrase or target_phrase
    match_plain = match_text[len(color) + 1 :].strip() if color and match_text.startswith(color + " ") else match_text
    for aliases, eng_cat, cls_list in _CATEGORY_TERMS:
        if any((cand and cand in aliases) or cand == eng_cat for cand in (match_text, match_plain)):
            category = eng_cat
            yw_classes = list(cls_list)
            break
    if not category:
        for aliases, eng_cat, cls_list in _CATEGORY_TERMS:
            if any(
                (re.search(rf"\b{re.escape(a)}\b", match_text) if a.isascii() else (a in text))
                for a in aliases
            ):
                category = eng_cat
                yw_classes = list(cls_list)
                break

    if not category:
        ascii_words = "".join(ch if (ch.isascii() and (ch.isalnum() or ch.isspace())) else " " for ch in match_text).strip()
        if color and ascii_words.startswith(color + " "):
            ascii_words = ascii_words[len(color) + 1 :].strip()
        category = ascii_words or "target object"
        yw_classes = [category]

    ascii_clean = " ".join(
        "".join(ch if (ch.isascii() and (ch.isalnum() or ch.isspace() or ch == "-")) else " " for ch in lower).split()
    )
    full_phrase = _strip_query_prefixes(ascii_clean).strip()
    pos_phrase = f"{color} {category}".strip()
    pos_prompts: list[str] = []
    if (
        full_phrase
        and full_phrase != pos_phrase
        and len(full_phrase.split()) <= 8
        and any(w in full_phrase for w in category.split())
    ):
        pos_prompts.append(f"{_article(full_phrase)} {full_phrase}")
    base_prompt = f"{_article(pos_phrase)} {pos_phrase}"
    if base_prompt not in pos_prompts:
        pos_prompts.append(base_prompt)
    for syn in _SYNONYM_PROMPTS.get(category, ()):
        syn_color = _extract_color(syn)
        if color and syn_color and syn_color != color:
            continue
        syn_phrase = syn if (not color or syn_color == color) else f"{color} {syn}"
        syn_prompt = f"{_article(syn_phrase)} {syn_phrase}"
        if syn_prompt not in pos_prompts:
            pos_prompts.append(syn_prompt)
    if "container" in category and color:
        pos_prompts.append(f"a large {color} rectangular box or container")
    if category == "desk lamp" and not color:
        pos_prompts.append("a table or floor lamp")

    office_negs = [neg for neg, skip_cats in _OFFICE_HARD_NEGATIVES if category not in skip_cats]
    negs: list[str] = [
        "an empty wall",
        "wooden or tiled floor",
        "a closed door or doorway",
        "a window",
        "a hallway corner",
        *_DISTRACTOR_NEGATIVES.get(category, ()),
        *office_negs,
    ]
    return pos_prompts, list(dict.fromkeys(negs)), yw_classes


def _is_small_object_query(instruction: str, yw_classes: Sequence[str] = ()) -> bool:
    """Return True when the target benefits from a zoomed center/tabletop proposal pass."""
    for cls_name in yw_classes:
        low = str(cls_name or "").strip().lower().replace("_", " ")
        if low in _SMALL_OBJECT_CATEGORIES:
            return True
    head = _extract_head_phrase(str(instruction or "").replace("_", " ")).lower()
    if head in _SMALL_OBJECT_CATEGORIES:
        return True
    return any(tok in head for tok in _SMALL_OBJECT_TOKENS)


def _compute_small_object_zoom_rois(
    w: int,
    h: int,
    lm_cands: Sequence[tuple[int, int, int, int, float, str]] = (),
) -> list[tuple[int, int, int, int]]:
    """Build center tabletop zoom ROI plus up to one disjoint desk/surface ROI."""
    if w < 200 or h < 160:
        return []
    center_roi = (
        int(round(0.20 * w)),
        int(round(0.18 * h)),
        int(round(0.80 * w)),
        int(round(0.84 * h)),
    )
    rois: list[tuple[int, int, int, int]] = [center_roi]
    min_w = max(160, int(round(0.32 * w)))
    min_h = max(120, int(round(0.32 * h)))
    for lx0, ly0, lx1, ly1, _lconf, label in lm_cands:
        if str(label or "").strip().lower() not in _TABLETOP_SUPPORT_LANDMARKS:
            continue
        dw, dh = max(1, lx1 - lx0), max(1, ly1 - ly0)
        rx0 = max(0, int(round(lx0 - 0.15 * dw)))
        rx1 = min(w, int(round(lx1 + 0.15 * dw)))
        ry0 = max(0, int(round(ly0 - 0.45 * dh)))
        ry1 = min(h, int(round(ly0 + 0.65 * dh)))
        if rx1 - rx0 < min_w:
            cx = (rx0 + rx1) // 2
            rx0 = max(0, min(w - min_w, cx - min_w // 2))
            rx1 = min(w, rx0 + min_w)
        if ry1 - ry0 < min_h:
            cy = (ry0 + ry1) // 2
            ry0 = max(0, min(h - min_h, cy - min_h // 2))
            ry1 = min(h, ry0 + min_h)
        roi = (rx0, ry0, rx1, ry1)
        if (rx1 - rx0) >= 120 and (ry1 - ry0) >= 96 and _box_iou(roi, center_roi) < 0.65:
            rois.append(roi)
            break
    return rois


def _merge_zoom_proposals(
    props: Sequence[tuple[int, int, int, int, float, str]],
    zoom_boxes: Sequence[tuple[int, int, int, int, float]],
) -> list[tuple[int, int, int, int, float, str]]:
    """Merge Stage-2 zoomed target boxes into proposals and drop coarse tiles when localized."""
    if not zoom_boxes:
        return list(props)
    tgt_props: list[tuple[int, int, int, int, float, str]] = [
        p for p in props if p[5] in {"yw", "yw_zoom"}
    ]
    other_props: list[tuple[int, int, int, int, float, str]] = [
        p for p in props if p[5] not in {"yw", "yw_zoom", "tile"}
    ]
    for zx0, zy0, zx1, zy1, zc in zoom_boxes[:4]:
        cand = (zx0, zy0, zx1, zy1)
        replaced = False
        for idx, existing in enumerate(tgt_props):
            if _box_iou(cand, existing[:4]) > 0.65:
                if zc > existing[4]:
                    tgt_props[idx] = (zx0, zy0, zx1, zy1, zc, "yw_zoom")
                replaced = True
                break
        if not replaced:
            tgt_props.append((zx0, zy0, zx1, zy1, zc, "yw_zoom"))
    tgt_props.sort(key=lambda item: item[4], reverse=True)
    return [*tgt_props[:8], *other_props][:16]


def _hsv_color_ratio(hue: np.ndarray, sat: np.ndarray, val: np.ndarray, color: str) -> float:
    if color in _CHROMATIC_COLORS:
        lo, hi, s_min, v_min = _CHROMATIC_COLORS[color]
        band = (hue >= lo) & (hue <= hi) if lo <= hi else (hue >= lo) | (hue <= hi)
        mask = band & (sat >= s_min) & (val >= v_min)
    elif color == "white":
        mask = (sat <= 45) & (val >= 175)
    elif color == "black":
        mask = val <= 55
    elif color == "gray":
        mask = (sat <= 45) & (val > 55) & (val < 175)
    elif color == "brown":
        mask = (hue >= 5) & (hue <= 26) & (sat >= 40) & (val >= 35) & (val <= 185)
    else:
        return 1.0
    return float(np.count_nonzero(mask)) / float(max(1, mask.size))


def _verify_box_color(bgr: np.ndarray, box: tuple[int, int, int, int], color: str) -> tuple[bool, float]:
    """Verify dominant interior HSV color to block bag-of-words color leaks."""
    if not color:
        return True, 1.0
    x0, y0, x1, y1 = box
    h, w = bgr.shape[:2]
    bw, bh = max(1, x1 - x0), max(1, y1 - y0)
    ix0 = max(0, int(x0 + 0.12 * bw))
    iy0 = max(0, int(y0 + 0.12 * bh))
    ix1 = min(w, int(x1 - 0.12 * bw))
    iy1 = min(h, int(y1 - 0.12 * bh))
    if ix1 <= ix0 or iy1 <= iy0:
        return False, 0.0
    hsv = cv2.cvtColor(bgr[iy0:iy1, ix0:ix1], cv2.COLOR_BGR2HSV)
    count_hues = _load_vision_fn("count_hues") if color in _CHROMATIC_COLORS else None
    hue, sat, val = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    ratios = {}
    if count_hues is not None:
        counts = count_hues(hsv, tuple(_CHROMATIC_COLORS.values()))
        area = hsv.shape[0] * hsv.shape[1]
        ratios = {key: n / area for key, n in zip(_CHROMATIC_COLORS, counts, strict=True)}
    target_r = ratios[color] if ratios else _hsv_color_ratio(hue, sat, val, color)
    if target_r < 0.16:
        return False, target_r
    if color in _CHROMATIC_COLORS:
        other_max = max(
            ratios[alt] if ratios else _hsv_color_ratio(hue, sat, val, alt)
            for alt in _CHROMATIC_COLORS
            if alt != color and not ({alt, color} == {"red", "orange"})
        )
        if other_max > 0.18 and target_r < 0.70 * other_max:
            return False, target_r
    return True, target_r


def _box_iou(a: tuple[int, int, int, int], b: tuple[int, int, int, int]) -> float:
    ix0, iy0 = max(a[0], b[0]), max(a[1], b[1])
    ix1, iy1 = min(a[2], b[2]), min(a[3], b[3])
    iw, ih = max(0, ix1 - ix0), max(0, iy1 - iy0)
    inter = float(iw * ih)
    if inter <= 0.0:
        return 0.0
    area_a = float(max(1, (a[2] - a[0]) * (a[3] - a[1])))
    area_b = float(max(1, (b[2] - b[0]) * (b[3] - b[1])))
    return inter / (area_a + area_b - inter)


def _box_contained_frac(inner: tuple[int, int, int, int], outer: tuple[int, int, int, int]) -> float:
    ix0, iy0 = max(inner[0], outer[0]), max(inner[1], outer[1])
    ix1, iy1 = min(inner[2], outer[2]), min(inner[3], outer[3])
    inter = float(max(0, ix1 - ix0) * max(0, iy1 - iy0))
    area_in = float(max(1, (inner[2] - inner[0]) * (inner[3] - inner[1])))
    return inter / area_in


def _padded_square_box(
    box: tuple[int, int, int, int],
    w: int,
    h: int,
    scale: float = 1.18,
) -> tuple[int, int, int, int]:
    x0, y0, x1, y1 = box
    bw, bh = max(1.0, float(x1 - x0)), max(1.0, float(y1 - y0))
    cx, cy = 0.5 * float(x0 + x1), 0.5 * float(y0 + y1)
    side = min(float(max(w, h)), max(bw, bh) * float(scale))
    rx0 = max(0.0, min(float(w) - side, cx - 0.5 * side)) if side < w else 0.0
    ry0 = max(0.0, min(float(h) - side, cy - 0.5 * side)) if side < h else 0.0
    ix0 = max(0, int(round(rx0)))
    iy0 = max(0, int(round(ry0)))
    ix1 = min(w, max(ix0 + 1, int(round(rx0 + side))))
    iy1 = min(h, max(iy0 + 1, int(round(ry0 + side))))
    return ix0, iy0, ix1, iy1


def _letterbox_square(bgr: np.ndarray) -> np.ndarray:
    """Pad extreme-aspect crops onto a median-color square canvas to avoid stretch distortion."""
    h, w = bgr.shape[:2]
    if h == w or max(h, w) / max(1, min(h, w)) <= 1.30:
        return bgr
    side = max(h, w)
    pad_col = tuple(int(v) for v in np.median(bgr.reshape(-1, 3), axis=0))
    canvas = np.full((side, side, 3), pad_col, dtype=np.uint8)
    oy, ox = (side - h) // 2, (side - w) // 2
    canvas[oy : oy + h, ox : ox + w] = bgr
    return canvas


def _load_siglip2_tokenizer(open_clip_mod: Any) -> Any:
    """Load cached GemmaTokenizerFast directly offline when HF Hub config lookup is blocked."""
    hub_dir = Path.home() / ".cache" / "huggingface" / "hub" / "models--timm--ViT-B-16-SigLIP2" / "snapshots"
    if hub_dir.is_dir():
        snaps = sorted(
            (p for p in hub_dir.iterdir() if p.is_dir() and ((p / "tokenizer.model").is_file() or (p / "tokenizer.json").is_file())),
            key=lambda p: p.stat().st_mtime,
            reverse=True,
        )
        if snaps:
            from transformers import GemmaTokenizerFast

            tok_hf = GemmaTokenizerFast.from_pretrained(str(snaps[0]), local_files_only=True)
            return lambda texts: tok_hf(
                list(texts),
                padding="max_length",
                max_length=64,
                truncation=True,
                return_tensors="pt",
            )["input_ids"]
    return open_clip_mod.get_tokenizer("ViT-B-16-SigLIP2")


def _siglip_subbox_match(mode: str, score: float, rel_prob: float, margin: float, sig_prob: float) -> bool:
    """Apply mode-specific SigLIP2 acceptance thresholds for close-up sub-box candidates."""
    if mode == "low_yw_large":
        return sig_prob >= 0.12 and rel_prob >= 0.88 and margin >= 0.022
    if mode == "small_center":
        return sig_prob >= 0.08 and rel_prob >= 0.85 and margin >= 0.020
    if mode == "small_center_low_yw":
        return sig_prob >= 0.14 and rel_prob >= 0.90 and margin >= 0.025
    if mode == "center_zoom":
        return (
            (sig_prob >= 0.08 and rel_prob >= 0.88 and margin >= 0.025)
            or (score >= 0.115 and rel_prob >= 0.94 and margin >= 0.035)
        )
    return _siglip_verify_match(score, rel_prob, margin, sig_prob)


def _siglip_verify_match(score: float, rel_prob: float, margin: float, sig_prob: float) -> bool:
    """Return True when a close-up SigLIP2 score shows clear positive target evidence."""
    return (
        (sig_prob >= 0.05 and rel_prob >= 0.78 and margin >= 0.012)
        or (score >= 0.098 and rel_prob >= 0.93 and margin >= 0.028)
        or (score >= 0.110 and rel_prob >= 0.90 and margin >= 0.028)
    )


def _clip_verify_match(score: float, rel_prob: float, margin: float) -> bool:
    """Return True when a CLIP ViT-B-32 crop shows margin-calibrated positive evidence."""
    return score >= 0.280 and rel_prob >= 0.68 and margin >= 0.015


def _recall_region_match(
    is_siglip: bool,
    mode: str,
    yw_conf: float,
    score: float,
    rel_prob: float,
    margin: float,
    sig_prob: float,
) -> bool:
    """Apply hypothesis-generation thresholds for GOAT memory-recall snapshot/splat crops."""
    if is_siglip:
        if mode == "yw_recall":
            return (
                (sig_prob >= 0.04 and rel_prob >= 0.72 and margin >= 0.010)
                or (yw_conf >= 0.12 and score >= 0.105 and rel_prob >= 0.80 and margin >= 0.018)
            )
        if mode == "full":
            return (
                (sig_prob >= 0.045 and rel_prob >= 0.76 and margin >= 0.012)
                or (score >= 0.098 and rel_prob >= 0.90 and margin >= 0.024)
            )
        return (
            (sig_prob >= 0.06 and rel_prob >= 0.84 and margin >= 0.020)
            or (score >= 0.112 and rel_prob >= 0.92 and margin >= 0.030)
        )
    if mode == "yw_recall":
        return (
            (yw_conf >= 0.14 and score >= 0.270 and rel_prob >= 0.58 and margin >= 0.010)
            or (score >= 0.284 and rel_prob >= 0.74 and margin >= 0.016)
        )
    if mode == "full":
        return score >= 0.276 and rel_prob >= 0.72 and margin >= 0.016
    return score >= 0.286 and rel_prob >= 0.86 and margin >= 0.024


def _clip_subbox_match(mode: str, score: float, rel_prob: float, margin: float) -> bool:
    """Apply mode-specific CLIP ViT-B-32 thresholds for close-up sub-box verification."""
    if mode == "center_zoom":
        return score >= 0.290 and rel_prob >= 0.90 and margin >= 0.030
    if mode == "small_center_low_yw":
        return score >= 0.285 and rel_prob >= 0.88 and margin >= 0.025
    if mode == "low_yw_large":
        return score >= 0.282 and rel_prob >= 0.85 and margin >= 0.022
    if mode == "small_center":
        return score >= 0.278 and rel_prob >= 0.82 and margin >= 0.018
    return score >= 0.278 and rel_prob >= 0.65 and margin >= 0.015


def _is_centered_small_subbox(
    bx0: int,
    by0: int,
    bx1: int,
    by1: int,
    yw_conf: float,
    w: int,
    h: int,
    min_yw: float = 0.35,
) -> bool:
    """Allow small high-confidence centered detections into close-up sub-box verification."""
    bw_s, bh_s = bx1 - bx0, by1 - by0
    if yw_conf < min_yw or min(bw_s, bh_s) < 12:
        return False
    cx_frac = ((bx0 + bx1) * 0.5) / max(1, w)
    cy_frac = ((by0 + by1) * 0.5) / max(1, h)
    return abs(cx_frac - 0.5) <= 0.28 and abs(cy_frac - 0.5) <= 0.28


def _is_border_clipped_sofa(
    pos_prompts: Sequence[str],
    box: tuple[int, int, int, int],
    w: int,
) -> bool:
    """Reject narrow side-clipped sofa boxes that lose the opposite armrest cue."""
    if not pos_prompts or pos_prompts[0] != "a sofa" or w <= 0:
        return False
    x0, _y0, x1, _y1 = box
    return (x0 <= 12 or x1 >= w - 12) and (x1 - x0) < 0.62 * float(w)


class FastVisionEngine:
    """Thread-safe GPU YOLO-World + CLIP Semantic Value Map engine."""

    def __init__(
        self,
        *,
        weights_path: Path | None = None,
        device: str = "",
        landmark_classes: Sequence[str] = _LANDMARK_CLASSES,
        clip_model: str = "auto",
    ) -> None:
        if clip_model == "clip":
            # OpenAI ViT-B-32 uses SimpleTokenizer; skip transformers scan when explicitly requested.
            sys.modules.setdefault("transformers", None)
        import open_clip
        import torch
        import torch.nn.functional as F
        import torchvision.ops as tv_ops
        from PIL import Image
        from ultralytics import YOLOWorld

        self._torch = torch
        self._F = F
        self._tv_ops = tv_ops
        self._pil_image = Image
        self._device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self._is_cuda = self._device.startswith("cuda") and torch.cuda.is_available()
        self._lock = threading.Lock()
        self._text_cache: dict[str, tuple[list[str], list[str], list[str], Any, Any]] = {}
        self._yw_text_cache: dict[str, Any] = {}
        self._yw_slot_cache: dict[tuple[tuple[str, ...], tuple[str, ...]], tuple[Any, Any, Any]] = {}
        self._yw_text_model: Any = None
        self._yw_graph: Any = None
        self._yw_static_x: Any = None
        self._yw_static_txt: Any = None
        self._yw_tgt_mask: Any = None
        self._yw_lm_mask: Any = None
        self._yw_out_tbox: Any = None
        self._yw_out_tconf: Any = None
        self._yw_out_tcls: Any = None
        self._yw_out_lbox: Any = None
        self._yw_out_lconf: Any = None
        self._yw_out_lcls: Any = None
        self._pin_bgr: Any = None
        self._pin_bgr_np: np.ndarray | None = None
        self._clip_graphs: dict[int, tuple[Any, Any, Any]] = {}
        self._clip_mean: Any = None
        self._clip_std: Any = None
        self._rust_hue_fn = _load_vision_fn("extract_hue_proposals")
        self._landmark_classes = tuple(landmark_classes)
        self._lm_name_to_idx: dict[str, int] = {c.lower(): i for i, c in enumerate(self._landmark_classes)}

        t0 = time.monotonic()
        mode = str(clip_model or "auto").strip().lower()
        self._is_siglip = False
        offline = os.environ.get("HF_HUB_OFFLINE", "").strip().lower() in {"1", "true", "yes"}
        siglip_snap_dir = Path.home() / ".cache" / "huggingface" / "hub" / "models--timm--ViT-B-16-SigLIP2" / "snapshots"
        has_siglip_local = any(siglip_snap_dir.glob("*/open_clip_pytorch_model.bin")) if siglip_snap_dir.is_dir() else False
        if mode in ("auto", "siglip2"):
            try:
                if mode == "auto" and offline and not has_siglip_local:
                    raise RuntimeError("SigLIP2 weights not cached locally under HF_HUB_OFFLINE")
                self._clip, _, self._preprocess = open_clip.create_model_and_transforms(
                    "ViT-B-16-SigLIP2",
                    pretrained="webli",
                    device=self._device,
                )
                self._tokenizer = _load_siglip2_tokenizer(open_clip)
                self._is_siglip = True
            except Exception as exc:
                if mode == "siglip2":
                    raise
                logger.warning("ViT-B-16-SigLIP2 unavailable offline (%s); falling back to ViT-B-32-quickgelu", exc)
        if not self._is_siglip:
            cached_clip = Path.home() / ".cache" / "clip" / "ViT-B-32.pt"
            use_cached_clip = cached_clip.is_file() and offline
            try:
                if use_cached_clip:
                    raise RuntimeError("HF_HUB_OFFLINE enabled")
                self._clip, _, self._preprocess = open_clip.create_model_and_transforms(
                    "ViT-B-32-quickgelu",
                    pretrained="openai",
                    device=self._device,
                )
            except Exception as exc:
                if not cached_clip.is_file():
                    raise
                if not use_cached_clip:
                    logger.warning("OpenAI CLIP HF lookup unavailable (%s); loading cached %s", exc, cached_clip)
                self._clip, _, self._preprocess = open_clip.create_model_and_transforms(
                    "ViT-B-32-quickgelu",
                    pretrained=str(cached_clip),
                    device=self._device,
                    weights_only=False,
                )
            self._tokenizer = open_clip.get_tokenizer("ViT-B-32-quickgelu")
        self._clip.eval()

        if self._is_siglip:
            self._clip_model_tag = "fast-vision:siglip2-vit-b-16"
            self._embed_dim = 768
            self._graph_batches = _SIGLIP_GRAPH_BATCHES
            self._clip_norm_mean = (0.5, 0.5, 0.5)
            self._clip_norm_std = (0.5, 0.5, 0.5)
            with torch.no_grad():
                self._logit_scale = float(self._clip.logit_scale.detach().exp().item())
                self._logit_bias = float(self._clip.logit_bias.detach().item())
        else:
            self._clip_model_tag = "fast-vision:clip-vit-b-32"
            self._embed_dim = 512
            self._graph_batches = _CLIP_GRAPH_BATCHES
            self._clip_norm_mean = (0.48145466, 0.4578275, 0.40821073)
            self._clip_norm_std = (0.26862954, 0.26130258, 0.27577711)
            self._logit_scale = 100.0
            self._logit_bias = 0.0

        self._lm_all_feats = (
            self._encode_text_ensemble([
                *[f"{_article(c)} {c}" for c in self._landmark_classes],
                *_LM_BG_NEGS,
            ])
            if self._landmark_classes
            else None
        )
        self._room_names = tuple(name for name, _desc in _ROOM_DESCRIPTIONS)
        with torch.no_grad():
            rtoks = self._tokenizer([desc for _name, desc in _ROOM_DESCRIPTIONS]).to(self._device)
            rfeats = self._clip.encode_text(rtoks).float()
            self._room_feats = rfeats / rfeats.norm(dim=-1, keepdim=True)
        self._room_prior_cache: dict[str, dict[str, float]] = {}

        if weights_path is None:
            cached = Path.home() / ".cache" / "ultralytics" / "yolov8s-worldv2.pt"
            weights_path = cached if cached.is_file() else Path("yolov8s-worldv2.pt")
        self._yw = YOLOWorld(str(weights_path))
        self._yw.to(self._device)
        self._active_classes: tuple[str, ...] = ()
        self._active_classes_key: tuple[tuple[str, ...], tuple[str, ...]] = ((), ())

        if self._is_cuda:
            self._init_cuda_graphs()
        else:
            self._yw.set_classes(list(self._landmark_classes))
            self._active_classes = self._landmark_classes

        self.detect(np.zeros((480, 640, 3), dtype=np.uint8), "warmup")
        self._text_cache.clear()
        logger.info(
            "FastVisionEngine ready (%s) on %s in %.2fs (weights=%s, cuda_graph=%s, rust_hue=%s)",
            self._clip_model_tag,
            self._device,
            time.monotonic() - t0,
            weights_path,
            self._yw_graph is not None,
            self._rust_hue_fn is not None,
        )

    def _init_cuda_graphs(self) -> None:
        torch = self._torch
        torch.backends.cudnn.benchmark = True
        torch.backends.cuda.matmul.allow_tf32 = True
        self._pin_bgr = torch.empty((480, 640, 3), dtype=torch.uint8, pin_memory=True)
        self._pin_bgr_np = self._pin_bgr.numpy()
        self._clip.visual.half().eval()
        self._clip_mean = torch.tensor(
            list(self._clip_norm_mean), device=self._device, dtype=torch.float32
        ).view(1, 3, 1, 1)
        self._clip_std = torch.tensor(
            list(self._clip_norm_std), device=self._device, dtype=torch.float32
        ).view(1, 3, 1, 1)
        with torch.no_grad():
            for bs in self._graph_batches:
                static_in = torch.zeros((bs, 3, 224, 224), device=self._device, dtype=torch.float16)
                for _ in range(3):
                    _ = self._clip.encode_image(static_in)
                torch.cuda.synchronize()
                g = torch.cuda.CUDAGraph()
                with torch.cuda.graph(g):
                    static_out = self._clip.encode_image(static_in)
                self._clip_graphs[bs] = (g, static_in, static_out)

            seed_classes = list(self._landmark_classes) or ["object"]
            init_pe = self._yw.model.get_text_pe(seed_classes, cache_clip_model=True)[0]
            for name, vec in zip(seed_classes, init_pe):
                self._yw_text_cache[name] = vec.detach().to(device=self._device, dtype=torch.float16)
            self._yw_text_model = getattr(self._yw.model, "clip_model", None)
            if hasattr(self._yw.model, "clip_model"):
                delattr(self._yw.model, "clip_model")

            self._yw.set_classes([f"__slot_{i}__" for i in range(_MAX_YW_CLASSES)])
            self._yw.model.fuse().eval().half()
            self._yw_static_x = torch.zeros((1, 3, 480, 640), device=self._device, dtype=torch.float16)
            self._yw_static_txt = torch.zeros((1, _MAX_YW_CLASSES, 512), device=self._device, dtype=torch.float16)
            self._yw_tgt_mask = torch.zeros((_MAX_YW_CLASSES, 1), device=self._device, dtype=torch.float16)
            self._yw_lm_mask = torch.zeros((_MAX_YW_CLASSES, 1), device=self._device, dtype=torch.float16)
            first_vec = next(iter(self._yw_text_cache.values()))
            self._yw_static_txt[0].copy_(first_vec.unsqueeze(0).expand(_MAX_YW_CLASSES, -1))

            def _fused_yw_forward():
                raw = self._yw.model.predict(self._yw_static_x, txt_feats=self._yw_static_txt)[0][0]
                t_scores = raw[4:, :] + self._yw_tgt_mask
                t_confs, t_cls = t_scores.max(dim=0)
                top_tc, top_ti = torch.topk(t_confs, _YW_TGT_TOPK, sorted=False)
                top_tcls = t_cls.gather(0, top_ti)
                top_tbox = raw[:4, :].index_select(1, top_ti)

                l_scores = raw[4:, :] + self._yw_lm_mask
                l_confs, l_cls = l_scores.max(dim=0)
                top_lc, top_li = torch.topk(l_confs, _YW_LM_TOPK, sorted=False)
                top_lcls = l_cls.gather(0, top_li)
                top_lbox = raw[:4, :].index_select(1, top_li)
                return top_tbox, top_tc, top_tcls, top_lbox, top_lc, top_lcls

            for _ in range(3):
                _fused_yw_forward()
            torch.cuda.synchronize()
            g_yw = torch.cuda.CUDAGraph()
            with torch.cuda.graph(g_yw):
                tbox, tc, tcls, lbox, lc, lcls = _fused_yw_forward()
            self._yw_graph = g_yw
            self._yw_out_tbox = tbox
            self._yw_out_tconf = tc
            self._yw_out_tcls = tcls
            self._yw_out_lbox = lbox
            self._yw_out_lconf = lc
            self._yw_out_lcls = lcls

    def _encode_text_ensemble(self, prompts: Sequence[str]) -> Any:
        all_texts = [tpl.format(p=p) for p in prompts for tpl in _PROMPT_TEMPLATES]
        tokens = self._tokenizer(all_texts).to(self._device)
        with self._torch.no_grad():
            feats = self._clip.encode_text(tokens).float()
            feats = feats / feats.norm(dim=-1, keepdim=True)
            feats = feats.view(len(prompts), len(_PROMPT_TEMPLATES), -1).mean(dim=1)
            feats = feats / feats.norm(dim=-1, keepdim=True)
        return feats

    def _get_prompts_and_features(self, instruction: str) -> tuple[list[str], list[str], list[str], Any, Any]:
        key = str(instruction or "").strip()
        cached = self._text_cache.get(key)
        if cached is not None:
            return cached
        pos_prompts, neg_prompts, yw_classes = _build_clip_prompts(key)
        phrase = pos_prompts[0].removeprefix("a ").removeprefix("an ")
        base_obj = f"{_article(phrase)} {phrase}"
        det_feats = self._encode_text_ensemble([*pos_prompts, *neg_prompts])
        if self._is_siglip:
            val_pos = [
                f"Seems like there is {base_obj} ahead",
                f"a view leading toward {base_obj}",
                f"a room or hallway containing {base_obj}",
                f"{base_obj} visible ahead",
            ]
            vp_feats = self._encode_text_ensemble(val_pos).mean(dim=0, keepdim=True)
            vp_feats = vp_feats / vp_feats.norm(dim=-1, keepdim=True)
            vn_feats = self._encode_text_ensemble(_VALUE_NEG_PROMPTS)
            val_feats = self._torch.cat((vp_feats, vn_feats), dim=0)
        else:
            val_prompts = [f"Seems like there is {base_obj} ahead", *_VALUE_NEG_PROMPTS]
            val_tokens = self._tokenizer(val_prompts).to(self._device)
            with self._torch.no_grad():
                val_feats = self._clip.encode_text(val_tokens).float()
                val_feats = val_feats / val_feats.norm(dim=-1, keepdim=True)
        entry = (pos_prompts, neg_prompts, yw_classes, det_feats, val_feats)
        if len(self._text_cache) > 64:
            self._text_cache.clear()
        self._text_cache[key] = entry
        return entry

    def _hue_boxes(self, bgr: np.ndarray, color: str) -> list[tuple[int, int, int, int]]:
        hue_bucket = _COLOR_TO_HUE_BUCKET.get(color)
        if not hue_bucket:
            return []
        h, w = bgr.shape[:2]
        hue_candidates: list[tuple[int, tuple[int, int, int, int]]] = []
        if self._rust_hue_fn is not None:
            for x0, y0, x1, y1, area in self._rust_hue_fn(np.ascontiguousarray(bgr, dtype=np.uint8), hue_bucket):
                hue_candidates.append((int(area), (int(x0), int(y0), int(x1), int(y1))))
        else:
            hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
            hue = hsv[:, :, 0]
            sat_val = (hsv[:, :, 1] > 85) & (hsv[:, :, 2] > 40)
            k_open = np.ones((5, 5), np.uint8)
            k_close = np.ones((7, 7), np.uint8)

            for bucket_name, ranges in _HUE_BUCKETS:
                if bucket_name != hue_bucket:
                    continue
                hue_mask = np.zeros((h, w), dtype=bool)
                for lo, hi in ranges:
                    hue_mask |= (hue >= lo) & (hue <= hi)
                mask = (sat_val & hue_mask).astype(np.uint8) * 255
                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k_open)
                mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k_close)
                n_labels, _labels, stats, _ = cv2.connectedComponentsWithStats(mask)
                for idx in range(1, n_labels):
                    bx, by, bw, bh, area = (int(v) for v in stats[idx])
                    if area < 400 or max(bw, bh) < 20 or min(bw, bh) < 10:
                        continue
                    px, py = max(4, int(bw * 0.12)), max(4, int(bh * 0.12))
                    cand = (max(0, bx - px), max(0, by - py), min(w, bx + bw + px), min(h, by + bh + py))
                    hue_candidates.append((area, cand))
            hue_candidates.sort(key=lambda item: item[0], reverse=True)
        return [cand for _area, cand in hue_candidates]

    @staticmethod
    def _assemble_proposals(
        tgt_boxes: Sequence[tuple[int, int, int, int, float]],
        lm_cands: Sequence[tuple[int, int, int, int, float, str]],
        hue_cands: Sequence[tuple[int, int, int, int]],
        *,
        w: int,
        h: int,
    ) -> list[tuple[int, int, int, int, float, str]]:
        props: list[tuple[int, int, int, int, float, str]] = [
            (x0, y0, x1, y1, yc, "yw") for (x0, y0, x1, y1, yc) in tgt_boxes[:6]
        ]
        tiles: list[tuple[int, int, int, int]] = []
        if not tgt_boxes:
            sx, sy = float(w) / 640.0, float(h) / 480.0
            tiles = [
                (
                    int(round(tx0 * sx)),
                    int(round(ty0 * sy)),
                    min(w, int(round(tx1 * sx))),
                    min(h, int(round(ty1 * sy))),
                )
                for tx0, ty0, tx1, ty1 in _MED_TILES
            ]
        if not (lm_cands or hue_cands or tiles):
            return props
        # One IoU is cheaper than converting both boxes for a PyO3 call.
        single_pair = len(props) == 1 and len(lm_cands) + len(hue_cands) == 1
        merge = None if single_pair else _load_vision_fn("merge_proposals")
        if merge is not None:
            props.extend(merge([p[:4] for p in props], [c[:4] for c in lm_cands], hue_cands, tiles))
            return props[:16]

        agnostic_added = 0
        for x0, y0, x1, y1, _lc, _cls in lm_cands:
            if agnostic_added >= 4:
                break
            if not any(_box_iou((x0, y0, x1, y1), p[:4]) > 0.65 for p in props):
                props.append((x0, y0, x1, y1, 0.0, "agnostic"))
                agnostic_added += 1
        hue_added = 0
        for cand in hue_cands:
            if hue_added >= 4:
                break
            if not any(_box_iou(cand, p[:4]) > 0.70 for p in props):
                props.append((*cand, 0.0, "hue"))
                hue_added += 1
        for tb in tiles:
            if not any(_box_iou(tb, p[:4]) > 0.65 for p in props):
                props.append((*tb, 0.0, "tile"))
        return props[:16]

    def _upload_bgr_gpu(self, bgr: np.ndarray) -> Any:
        if (
            self._pin_bgr_np is not None
            and bgr.shape == (480, 640, 3)
            and bgr.dtype == np.uint8
        ):
            np.copyto(self._pin_bgr_np, bgr)
            t = self._pin_bgr.to(self._device, non_blocking=False)
        else:
            arr = np.require(bgr, dtype=np.uint8, requirements=("C", "W"))
            t = self._torch.from_numpy(arr).to(self._device)
        return t.permute(2, 0, 1).flip(0).unsqueeze(0).float().mul_(1.0 / 255.0)

    def _fill_yw_txt_slots(self, yw_classes: list[str]) -> list[str]:
        trimmed = list(dict.fromkeys([*yw_classes[:6], *self._landmark_classes]))[:_MAX_YW_CLASSES]
        if not trimmed:
            trimmed = ["object"]
        target_set = {c.lower() for c in yw_classes[:6]}
        lm_set = {c.lower() for c in self._landmark_classes}
        cache_key = (tuple(trimmed), tuple(sorted(target_set)))
        if cache_key == self._active_classes_key:
            return trimmed
        cached = self._yw_slot_cache.get(cache_key)
        if cached is None:
            missing = [c for c in trimmed if c not in self._yw_text_cache]
            if missing:
                if len(self._yw_text_cache) > 256:
                    pinned = {k: self._yw_text_cache[k] for k in self._landmark_classes if k in self._yw_text_cache}
                    self._yw_text_cache = pinned
                with self._torch.no_grad():
                    toks = self._yw_text_model.tokenize(missing)
                    emb = self._yw_text_model.encode_text(toks).detach()
                for name, vec in zip(missing, emb):
                    self._yw_text_cache[name] = vec.to(device=self._device, dtype=self._torch.float16)
            stacked = self._torch.stack([self._yw_text_cache[c] for c in trimmed], dim=0)
            k = len(trimmed)
            txt_buf = self._torch.empty((_MAX_YW_CLASSES, 512), device=self._device, dtype=self._torch.float16)
            txt_buf[:k].copy_(stacked)
            if k < _MAX_YW_CLASSES:
                txt_buf[k:].copy_(stacked[:1].expand(_MAX_YW_CLASSES - k, -1))
            tgt_mask_buf = self._torch.full((_MAX_YW_CLASSES, 1), -1.0, device=self._device, dtype=self._torch.float16)
            lm_mask_buf = self._torch.full((_MAX_YW_CLASSES, 1), -1.0, device=self._device, dtype=self._torch.float16)
            for idx, name in enumerate(trimmed):
                low = name.lower()
                if low in target_set:
                    tgt_mask_buf[idx, 0] = 0.0
                if low in lm_set:
                    lm_mask_buf[idx, 0] = 0.0
            if len(self._yw_slot_cache) > 64:
                self._yw_slot_cache.clear()
            cached = (txt_buf, tgt_mask_buf, lm_mask_buf)
            self._yw_slot_cache[cache_key] = cached
        self._yw_static_txt[0].copy_(cached[0])
        self._yw_tgt_mask.copy_(cached[1])
        self._yw_lm_mask.copy_(cached[2])
        self._active_classes_key = cache_key
        return trimmed

    def _prepare_yw_input_gpu(self, gpu_rgb_f32: Any) -> tuple[float, float, float]:
        _, _, h, w = gpu_rgb_f32.shape
        if h == 480 and w == 640:
            self._yw_static_x.copy_(gpu_rgb_f32.half())
            return 1.0, 0.0, 0.0
        r = min(480.0 / max(1, h), 640.0 / max(1, w))
        new_w, new_h = int(round(w * r)), int(round(h * r))
        left = int(round((640 - new_w) * 0.5 - 0.1))
        top = int(round((480 - new_h) * 0.5 - 0.1))
        resized = self._F.interpolate(gpu_rgb_f32, size=(new_h, new_w), mode="bilinear", align_corners=False).half()
        self._yw_static_x.fill_(114.0 / 255.0)
        self._yw_static_x[:, :, top : top + new_h, left : left + new_w].copy_(resized)
        return r, float(left), float(top)

    @staticmethod
    def _decode_target_boxes(
        raw_t: Sequence[tuple[int, int, int, int, float]],
        *,
        w: int,
        h: int,
        min_side: int = 10,
        min_long: int = 16,
        min_area: int = 180,
    ) -> list[tuple[int, int, int, int, float]]:
        frame_area = float(max(1, h * w))
        filtered: list[tuple[int, int, int, int, float]] = []
        for x0, y0, x1, y1, conf in raw_t:
            if conf < 0.030:
                continue
            cx0, cy0, cx1, cy1 = max(0, x0), max(0, y0), min(w, x1), min(h, y1)
            bw, bh = cx1 - cx0, cy1 - cy0
            area = bw * bh
            if min(bw, bh) >= min_side and max(bw, bh) >= min_long and area >= min_area and float(area) <= 0.78 * frame_area:
                filtered.append((cx0, cy0, cx1, cy1, float(conf)))
        filtered.sort(key=lambda item: item[4], reverse=True)
        out: list[tuple[int, int, int, int, float]] = []
        for cand in filtered:
            if any(_box_iou(cand[:4], kept[:4]) > 0.65 for kept in out):
                continue
            out.append(cand)
            if len(out) >= 8:
                break
        return out

    @staticmethod
    def _decode_landmark_cands(
        raw_l: Sequence[tuple[int, int, int, int, float, int]],
        all_classes: Sequence[str],
        *,
        w: int,
        h: int,
    ) -> list[tuple[int, int, int, int, float, str]]:
        filtered: list[tuple[int, int, int, int, float, str]] = []
        for x0, y0, x1, y1, conf, cls_idx in raw_l:
            if conf < 0.14 or not (0 <= cls_idx < len(all_classes)):
                continue
            cx0, cy0, cx1, cy1 = max(0, x0), max(0, y0), min(w, x1), min(h, y1)
            if (cx1 - cx0) >= 20 and (cy1 - cy0) >= 20:
                filtered.append((cx0, cy0, cx1, cy1, float(conf), all_classes[cls_idx]))
        filtered.sort(key=lambda item: item[4], reverse=True)
        out: list[tuple[int, int, int, int, float, str]] = []
        for cand in filtered:
            if any(kept[5] == cand[5] and _box_iou(cand[:4], kept[:4]) > 0.60 for kept in out):
                continue
            out.append(cand)
            if len(out) >= 10:
                break
        return out

    def _filtered_hue_cands(
        self,
        bgr: np.ndarray,
        tgt_boxes: Sequence[tuple[int, int, int, int, float]],
        color: str,
        *,
        w: int,
        h: int,
    ) -> list[tuple[int, int, int, int]]:
        if not color:
            return []
        wrong_color_yw = [
            c[:4]
            for c in tgt_boxes
            if c[4] >= 0.15 and not _verify_box_color(bgr, c[:4], color)[0]
        ]
        kept: list[tuple[int, int, int, int]] = []
        for cand in self._hue_boxes(bgr, color):
            padded = _padded_square_box(cand, w, h, 1.18)
            if any(
                _box_contained_frac(cand, wb) >= 0.45
                or _box_contained_frac(wb, padded) >= 0.25
                or _box_iou(padded, wb) >= 0.15
                for wb in wrong_color_yw
            ):
                continue
            if _verify_box_color(bgr, padded, color)[0]:
                kept.append(cand)
        return kept

    def _propose_regions_gpu(
        self,
        bgr: np.ndarray,
        gpu_rgb_f32: Any,
        yw_classes: list[str],
        *,
        color: str,
    ) -> tuple[list[tuple[int, int, int, int, float, str]], list[tuple[int, int, int, int, float, str]]]:
        h, w = bgr.shape[:2]
        all_classes = self._fill_yw_txt_slots(yw_classes)
        ratio, pad_x, pad_y = self._prepare_yw_input_gpu(gpu_rgb_f32)
        with self._torch.no_grad():
            self._yw_graph.replay()
            t_cxywh = self._yw_out_tbox.float().T.cpu().tolist()
            t_conf = self._yw_out_tconf.float().cpu().tolist()
            l_cxywh = self._yw_out_lbox.float().T.cpu().tolist()
            l_conf = self._yw_out_lconf.float().cpu().tolist()
            l_cls = self._yw_out_lcls.cpu().tolist()

        inv_ratio = 1.0 / ratio
        raw_t = [
            (
                int(round(((cx - 0.5 * bw_t) - pad_x) * inv_ratio)),
                int(round(((cy - 0.5 * bh_t) - pad_y) * inv_ratio)),
                int(round(((cx + 0.5 * bw_t) - pad_x) * inv_ratio)),
                int(round(((cy + 0.5 * bh_t) - pad_y) * inv_ratio)),
                float(cv),
            )
            for (cx, cy, bw_t, bh_t), cv in zip(t_cxywh, t_conf)
            if cv >= 0.030
        ]
        raw_l = [
            (
                int(round(((cx - 0.5 * bw_t) - pad_x) * inv_ratio)),
                int(round(((cy - 0.5 * bh_t) - pad_y) * inv_ratio)),
                int(round(((cx + 0.5 * bw_t) - pad_x) * inv_ratio)),
                int(round(((cy + 0.5 * bh_t) - pad_y) * inv_ratio)),
                float(cv),
                int(ci),
            )
            for (cx, cy, bw_t, bh_t), cv, ci in zip(l_cxywh, l_conf, l_cls)
            if cv >= 0.14
        ]
        tgt_boxes = self._decode_target_boxes(raw_t, w=w, h=h)
        lm_cands = self._decode_landmark_cands(raw_l, all_classes, w=w, h=h)
        hue_cands = self._filtered_hue_cands(bgr, tgt_boxes, color, w=w, h=h)
        props = self._assemble_proposals(tgt_boxes, lm_cands, hue_cands, w=w, h=h)
        return props, lm_cands

    def _propose_regions(
        self,
        bgr: np.ndarray,
        yw_classes: list[str],
        *,
        color: str,
    ) -> tuple[list[tuple[int, int, int, int, float, str]], list[tuple[int, int, int, int, float, str]]]:
        if self._yw_graph is not None:
            return self._propose_regions_gpu(bgr, self._upload_bgr_gpu(bgr), yw_classes, color=color)
        h, w = bgr.shape[:2]
        all_classes = list(dict.fromkeys([*yw_classes[:6], *self._landmark_classes]))[:_MAX_YW_CLASSES]
        cls_tuple = tuple(all_classes)
        if cls_tuple != self._active_classes:
            self._yw.set_classes(list(cls_tuple))
            self._active_classes = cls_tuple

        target_set = {c.lower() for c in yw_classes[:6]}
        lm_set = {c.lower() for c in self._landmark_classes}
        res = self._yw.predict(bgr, conf=0.030, verbose=False)[0]
        raw_t: list[tuple[int, int, int, int, float]] = []
        raw_l: list[tuple[int, int, int, int, float, int]] = []
        if res.boxes is not None:
            for box in res.boxes:
                x1, y1, x2, y2 = (int(round(v)) for v in box.xyxy[0].tolist())
                yw_conf = float(box.conf[0].item()) if box.conf is not None else 0.0
                cls_idx = int(box.cls[0].item()) if getattr(box, "cls", None) is not None else -1
                if not (0 <= cls_idx < len(all_classes)):
                    continue
                low = all_classes[cls_idx].lower()
                if low in target_set:
                    raw_t.append((x1, y1, x2, y2, yw_conf))
                if low in lm_set:
                    raw_l.append((x1, y1, x2, y2, yw_conf, cls_idx))
        tgt_boxes = self._decode_target_boxes(raw_t, w=w, h=h)
        lm_cands = self._decode_landmark_cands(raw_l, all_classes, w=w, h=h)
        hue_cands = self._filtered_hue_cands(bgr, tgt_boxes, color, w=w, h=h)
        props = self._assemble_proposals(tgt_boxes, lm_cands, hue_cands, w=w, h=h)
        return props, lm_cands

    def _propose_zoom_target_boxes(
        self,
        bgr: np.ndarray,
        gpu_rgb_f32: Any | None,
        rois: Sequence[tuple[int, int, int, int]],
        yw_classes: list[str],
    ) -> list[tuple[int, int, int, int, float]]:
        """Run Stage-2 YOLO-World target proposal on zoomed tabletop/center ROIs."""
        h, w = bgr.shape[:2]
        raw_zoom: list[tuple[int, int, int, int, float]] = []
        if self._yw_graph is not None and gpu_rgb_f32 is not None:
            for rx0, ry0, rx1, ry1 in rois:
                crop_gpu = gpu_rgb_f32[:, :, ry0:ry1, rx0:rx1]
                ratio, pad_x, pad_y = self._prepare_yw_input_gpu(crop_gpu)
                with self._torch.no_grad():
                    self._yw_graph.replay()
                    t_cxywh = self._yw_out_tbox.float().T.cpu().tolist()
                    t_conf = self._yw_out_tconf.float().cpu().tolist()
                inv_ratio = 1.0 / ratio
                for (cx, cy, bw_t, bh_t), cv in zip(t_cxywh, t_conf):
                    if cv < 0.030:
                        continue
                    bx0 = rx0 + int(round(((cx - 0.5 * bw_t) - pad_x) * inv_ratio))
                    by0 = ry0 + int(round(((cy - 0.5 * bh_t) - pad_y) * inv_ratio))
                    bx1 = rx0 + int(round(((cx + 0.5 * bw_t) - pad_x) * inv_ratio))
                    by1 = ry0 + int(round(((cy + 0.5 * bh_t) - pad_y) * inv_ratio))
                    raw_zoom.append((bx0, by0, bx1, by1, float(cv)))
        elif getattr(self, "_yw", None) is not None:
            all_classes = list(self._active_classes) if getattr(self, "_active_classes", None) else list(yw_classes[:6])
            target_set = {c.lower() for c in yw_classes[:6]}
            for rx0, ry0, rx1, ry1 in rois:
                res = self._yw.predict(bgr[ry0:ry1, rx0:rx1], conf=0.030, verbose=False)[0]
                if res.boxes is None:
                    continue
                for box in res.boxes:
                    x1, y1, x2, y2 = (int(round(v)) for v in box.xyxy[0].tolist())
                    yw_conf = float(box.conf[0].item()) if box.conf is not None else 0.0
                    cls_idx = int(box.cls[0].item()) if getattr(box, "cls", None) is not None else -1
                    if 0 <= cls_idx < len(all_classes) and all_classes[cls_idx].lower() in target_set:
                        raw_zoom.append((rx0 + x1, ry0 + y1, rx0 + x2, ry0 + y2, yw_conf))
        return self._decode_target_boxes(raw_zoom, w=w, h=h, min_side=8, min_long=12, min_area=110)

    def _augment_small_object_proposals(
        self,
        bgr: np.ndarray,
        gpu_rgb_f32: Any | None,
        props: list[tuple[int, int, int, int, float, str]],
        lm_cands: Sequence[tuple[int, int, int, int, float, str]],
        yw_classes: list[str],
        *,
        color: str,
    ) -> list[tuple[int, int, int, int, float, str]]:
        """Run Stage-2 zoomed proposal pass when full-frame misses or weakly detects a small target."""
        h, w = bgr.shape[:2]
        if w < 200 or h < 160:
            return props
        if max((p[4] for p in props if p[5] == "yw"), default=0.0) >= 0.35:
            return props
        rois = _compute_small_object_zoom_rois(w, h, lm_cands)
        if not rois:
            return props
        zoom_boxes = self._propose_zoom_target_boxes(bgr, gpu_rgb_f32, rois, yw_classes)
        if color:
            zoom_boxes = [zb for zb in zoom_boxes if _verify_box_color(bgr, zb[:4], color)[0]]
        return _merge_zoom_proposals(props, zoom_boxes)

    def _gpu_clip_crops_batch(self, gpu_rgb_f32: Any, boxes: Sequence[tuple[int, int, int, int]]) -> Any:
        if not boxes:
            return self._torch.empty((0, 3, 224, 224), device=self._device, dtype=self._torch.float16)
        rois: list[list[float]] = []
        for x0, y0, x1, y1 in boxes:
            bw = max(1.0, float(x1 - x0))
            bh = max(1.0, float(y1 - y0))
            side = min(bw, bh)
            cx = 0.5 * float(x0 + x1)
            cy = 0.5 * float(y0 + y1)
            rois.append([0.0, cx - 0.5 * side, cy - 0.5 * side, cx + 0.5 * side, cy + 0.5 * side])
        rois_t = self._torch.tensor(rois, device=self._device, dtype=self._torch.float32)
        crops = self._tv_ops.roi_align(
            gpu_rgb_f32,
            rois_t,
            output_size=(224, 224),
            spatial_scale=1.0,
            sampling_ratio=2,
            aligned=True,
        )
        return ((crops - self._clip_mean) / self._clip_std).half()

    @staticmethod
    def _square_roi(box: tuple[int, int, int, int], w: int, h: int, scale: float) -> tuple[float, float, float, float]:
        x0, y0, x1, y1 = box
        bw, bh = max(1.0, float(x1 - x0)), max(1.0, float(y1 - y0))
        cx, cy = 0.5 * float(x0 + x1), 0.5 * float(y0 + y1)
        side = min(float(max(w, h)), max(bw, bh) * float(scale))
        rx0 = max(0.0, min(float(w) - side, cx - 0.5 * side)) if side < w else 0.0
        ry0 = max(0.0, min(float(h) - side, cy - 0.5 * side)) if side < h else 0.0
        return (rx0, ry0, min(float(w), rx0 + side), min(float(h), ry0 + side))

    def _gpu_padded_crops(
        self,
        gpu_rgb_f32: Any,
        boxes: Sequence[tuple[int, int, int, int]],
        *,
        scale: float = 1.18,
    ) -> Any:
        if not boxes:
            return self._torch.empty((0, 3, 224, 224), device=self._device, dtype=self._torch.float16)
        _, _, h, w = gpu_rgb_f32.shape
        crops_list: list[Any] = []
        for box in boxes:
            rx0, ry0, rx1, ry1 = self._square_roi(box, w, h, scale)
            ix0 = max(0, min(w - 1, int(round(rx0))))
            iy0 = max(0, min(h - 1, int(round(ry0))))
            ix1 = min(w, max(ix0 + 1, int(round(rx1))))
            iy1 = min(h, max(iy0 + 1, int(round(ry1))))
            patch = gpu_rgb_f32[:, :, iy0:iy1, ix0:ix1]
            crops_list.append(
                self._F.interpolate(
                    patch, size=(224, 224), mode="bicubic", align_corners=False, antialias=True
                ).clamp_(0.0, 1.0)
            )
        crops = crops_list[0] if len(crops_list) == 1 else self._torch.cat(crops_list, dim=0)
        return ((crops - self._clip_mean) / self._clip_std).half()

    def _gpu_sector_crops(self, gpu_rgb_f32: Any) -> Any:
        """Slice exact Left/Center/Right vertical strips plus full frame without square expansion."""
        _, _, _h, w = gpu_rgb_f32.shape
        sw = min(w, max(16, int(round(0.45 * w))))
        cx0 = max(0, (w - sw) // 2)
        rx0 = max(0, w - sw)
        strips = self._torch.cat(
            (
                gpu_rgb_f32[:, :, :, :sw],
                gpu_rgb_f32[:, :, :, cx0 : cx0 + sw],
                gpu_rgb_f32[:, :, :, rx0 : rx0 + sw],
            ),
            dim=0,
        )
        sec3 = self._F.interpolate(
            strips, size=(224, 224), mode="bicubic", align_corners=False, antialias=True
        ).clamp_(0.0, 1.0)
        full = self._F.interpolate(
            gpu_rgb_f32, size=(224, 224), mode="bicubic", align_corners=False, antialias=True
        ).clamp_(0.0, 1.0)
        crops = self._torch.cat((sec3, full), dim=0)
        return ((crops - self._clip_mean) / self._clip_std).half()

    def _encode_padded_cpu(
        self,
        bgr: np.ndarray,
        boxes: Sequence[tuple[int, int, int, int]],
        *,
        scale: float = 1.18,
    ) -> Any:
        if not boxes:
            return self._torch.empty((0, self._embed_dim), device=self._device, dtype=self._torch.float32)
        h, w = bgr.shape[:2]
        crops_rgb: list[np.ndarray] = []
        for box in boxes:
            rx0, ry0, rx1, ry1 = self._square_roi(box, w, h, scale)
            ix0, iy0 = max(0, int(round(rx0))), max(0, int(round(ry0)))
            ix1, iy1 = min(w, max(ix0 + 1, int(round(rx1)))), min(h, max(iy0 + 1, int(round(ry1))))
            crops_rgb.append(cv2.cvtColor(bgr[iy0:iy1, ix0:ix1], cv2.COLOR_BGR2RGB))
        return self._encode_crops(crops_rgb)

    @staticmethod
    def _multiscale_square_boxes(box: tuple[int, int, int, int], w: int, h: int) -> tuple[tuple[float, float, float, float], tuple[float, float, float, float]]:
        return (
            FastVisionEngine._square_roi(box, w, h, 1.10),
            FastVisionEngine._square_roi(box, w, h, 1.38),
        )

    def _gpu_multiscale_crops(self, gpu_rgb_f32: Any, boxes: Sequence[tuple[int, int, int, int]]) -> Any:
        if not boxes:
            return self._torch.empty((0, 3, 224, 224), device=self._device, dtype=self._torch.float16)
        _, _, h, w = gpu_rgb_f32.shape
        rois: list[list[float]] = []
        for box in boxes:
            s1, s2 = self._multiscale_square_boxes(box, w, h)
            rois.append([0.0, s1[0], s1[1], s1[2], s1[3]])
            rois.append([0.0, s2[0], s2[1], s2[2], s2[3]])
        rois_t = self._torch.tensor(rois, device=self._device, dtype=self._torch.float32)
        crops = self._tv_ops.roi_align(
            gpu_rgb_f32,
            rois_t,
            output_size=(224, 224),
            spatial_scale=1.0,
            sampling_ratio=2,
            aligned=True,
        )
        return ((crops - self._clip_mean) / self._clip_std).half()

    @staticmethod
    def _fuse_multiscale_feats(feats_2n: Any) -> Any:
        n = int(feats_2n.shape[0]) // 2
        if n == 0:
            return feats_2n[:0]
        pairs = feats_2n.view(n, 2, -1)
        fused = 0.75 * pairs[:, 0, :] + 0.25 * pairs[:, 1, :]
        return fused / fused.norm(dim=-1, keepdim=True)

    def _encode_multiscale_cpu(self, bgr: np.ndarray, boxes: Sequence[tuple[int, int, int, int]]) -> Any:
        if not boxes:
            return self._torch.empty((0, self._embed_dim), device=self._device, dtype=self._torch.float32)
        h, w = bgr.shape[:2]
        crops_rgb: list[np.ndarray] = []
        for box in boxes:
            for rx0, ry0, rx1, ry1 in self._multiscale_square_boxes(box, w, h):
                ix0, iy0 = max(0, int(round(rx0))), max(0, int(round(ry0)))
                ix1, iy1 = min(w, max(ix0 + 1, int(round(rx1)))), min(h, max(iy0 + 1, int(round(ry1))))
                crops_rgb.append(cv2.cvtColor(bgr[iy0:iy1, ix0:ix1], cv2.COLOR_BGR2RGB))
        return self._fuse_multiscale_feats(self._encode_crops(crops_rgb))

    def _encode_gpu_crops(self, crops_fp16: Any) -> Any:
        n = int(crops_fp16.shape[0])
        if n == 0:
            return self._torch.empty((0, self._embed_dim), device=self._device, dtype=self._torch.float32)
        with self._torch.no_grad():
            if not self._clip_graphs:
                feats = self._clip.encode_image(crops_fp16).float()
                return feats / feats.norm(dim=-1, keepdim=True)
            out_chunks: list[Any] = []
            max_bs = self._graph_batches[-1]
            for start in range(0, n, max_bs):
                chunk = crops_fp16[start : start + max_bs]
                cn = int(chunk.shape[0])
                bs = next((b for b in self._graph_batches if b >= cn), max_bs)
                g, static_in, static_out = self._clip_graphs[bs]
                static_in[:cn].copy_(chunk)
                if bs > cn:
                    static_in[cn:bs].copy_(chunk[:1].expand(bs - cn, -1, -1, -1))
                g.replay()
                out_chunks.append(static_out[:cn].float().clone())
            feats = out_chunks[0] if len(out_chunks) == 1 else self._torch.cat(out_chunks, dim=0)
            return feats / feats.norm(dim=-1, keepdim=True)

    def _encode_crops(self, crops_rgb: list[np.ndarray]) -> Any:
        batch = self._torch.stack([self._preprocess(self._pil_image.fromarray(c)) for c in crops_rgb]).to(self._device)
        with self._torch.no_grad():
            if self._is_cuda:
                with self._torch.amp.autocast("cuda"):
                    img_feats = self._clip.encode_image(batch)
            else:
                img_feats = self._clip.encode_image(batch)
            img_feats = img_feats.float()
            return img_feats / img_feats.norm(dim=-1, keepdim=True)

    def _score_features(
        self,
        img_feats: Any,
        text_feats: Any,
        n_pos: int,
    ) -> list[tuple[float, float, float, int, float]]:
        sims = (img_feats @ text_feats.T).float()
        pos_s = sims[:, :n_pos].max(dim=1).values
        neg_vals = sims[:, n_pos:]
        best_neg_vals, best_neg_idxs = neg_vals.max(dim=1)
        rel_probs = self._torch.softmax(
            self._logit_scale * self._torch.cat((pos_s.unsqueeze(1), neg_vals), dim=1), dim=1
        )[:, 0]
        if self._is_siglip:
            sig_probs = self._torch.sigmoid(self._logit_scale * pos_s + self._logit_bias)
        else:
            sig_probs = rel_probs
        margins = pos_s - best_neg_vals
        return [
            (float(ps), float(pr), float(mg), int(ni), float(sp))
            for ps, pr, mg, ni, sp in zip(
                pos_s.cpu().tolist(),
                rel_probs.cpu().tolist(),
                margins.cpu().tolist(),
                best_neg_idxs.cpu().tolist(),
                sig_probs.cpu().tolist(),
            )
        ]

    def _score_crops(
        self,
        crops_rgb: list[np.ndarray],
        text_feats: Any,
        n_pos: int,
    ) -> list[tuple[float, float, float, int, float]]:
        return self._score_features(self._encode_crops(crops_rgb), text_feats, n_pos)

    def _value_from_features(self, sector_feats: Any, val_feats: Any) -> tuple[list[float], float]:
        sims = (sector_feats @ val_feats.T).float()
        pos_s = sims[:, 0]
        neg_s = sims[:, 1:].max(dim=1).values
        temp = 45.0 if self._is_siglip else 25.0
        probs = self._torch.softmax(temp * self._torch.stack((pos_s, neg_s), dim=1), dim=1)[:, 0]
        vals = [round(float(v), 4) for v in probs.cpu().tolist()]
        return vals[:3], vals[3]

    def _compute_value_sectors(self, rgb: np.ndarray, val_feats: Any) -> tuple[list[float], float]:
        _h, w = rgb.shape[:2]
        crops = [
            rgb[:, : max(16, int(round(0.45 * w)))],
            rgb[:, max(0, int(round(0.275 * w))) : max(16, int(round(0.725 * w)))],
            rgb[:, min(w - 16, int(round(0.55 * w))) :],
            rgb,
        ]
        return self._value_from_features(self._encode_crops(crops), val_feats)

    @staticmethod
    def _sector_boxes(w: int, h: int) -> tuple[tuple[int, int, int, int], ...]:
        return (
            (0, 0, max(16, int(round(0.45 * w))), h),
            (max(0, int(round(0.275 * w))), 0, max(16, int(round(0.725 * w))), h),
            (min(w - 16, int(round(0.55 * w))), 0, w, h),
            (0, 0, w, h),
        )

    def _verify_landmarks(
        self,
        lm_verify_cands: Sequence[tuple[int, int, int, int, float, str]],
        box_to_idx: dict[tuple[int, int, int, int], int],
        box_feats: Any,
        *,
        w: int,
        h: int,
    ) -> list[dict[str, Any]]:
        if not lm_verify_cands or self._lm_all_feats is None:
            return []
        idxs = [box_to_idx[c[:4]] for c in lm_verify_cands]
        cand_feats = box_feats[idxs]
        sims_cpu = (cand_feats @ self._lm_all_feats.T).float().cpu().tolist()
        landmarks: list[dict[str, Any]] = []
        for row_vals, (x0, y0, x1, y1, yw_conf, cls_name) in zip(sims_cpu, lm_verify_cands):
            cls_idx = self._lm_name_to_idx.get(cls_name.lower())
            if cls_idx is None:
                continue
            own_s = float(row_vals[cls_idx])
            best_other = max(
                (float(v) for j, v in enumerate(row_vals) if j != cls_idx),
                default=-1.0,
            )
            if self._is_siglip:
                if own_s < 0.115 or (own_s - best_other) < 0.010:
                    continue
                logit = max(-60.0, min(60.0, self._logit_scale * own_s + self._logit_bias))
                sig_p = 1.0 / (1.0 + math.exp(-logit))
                lm_conf = round(min(1.0, 0.55 * yw_conf + 0.45 * sig_p), 3)
            else:
                if own_s < 0.275 or (own_s - best_other) < 0.005:
                    continue
                lm_conf = round(yw_conf, 3)
            lb = (x0, y0, x1, y1)
            if any(ex["label"] == cls_name and _box_iou(lb, tuple(ex["bbox"])) > 0.65 for ex in landmarks):
                continue
            landmarks.append({
                "label": cls_name,
                "conf": lm_conf,
                "bbox": [x0, y0, x1, y1],
                "point_norm": [
                    round(((x0 + x1) * 0.5 / max(1, w)) * 1000.0, 1),
                    round(((y0 + y1) * 0.5 / max(1, h)) * 1000.0, 1),
                ],
            })
            if len(landmarks) >= 8:
                break
        return landmarks

    @staticmethod
    def _collect_unique_boxes(
        props: Sequence[tuple[int, int, int, int, float, str]],
        lm_verify_cands: Sequence[tuple[int, int, int, int, float, str]],
    ) -> tuple[list[tuple[int, int, int, int]], dict[tuple[int, int, int, int], int]]:
        unique_boxes: list[tuple[int, int, int, int]] = []
        box_to_idx: dict[tuple[int, int, int, int], int] = {}
        for item in (*props, *lm_verify_cands):
            bx = item[:4]
            if bx not in box_to_idx:
                box_to_idx[bx] = len(unique_boxes)
                unique_boxes.append(bx)
        return unique_boxes, box_to_idx

    @staticmethod
    def _empty_detect_response(
        landmarks: list[dict[str, Any]],
        *,
        reason: str,
        t0: float,
    ) -> dict[str, Any]:
        return {
            "detected": False,
            "point_norm": None,
            "bbox": None,
            "bbox_area_frac": 0.0,
            "coarse_match": False,
            "yw_conf": 0.0,
            "score": 0.0,
            "prob": 0.0,
            "margin": 0.0,
            "landmarks": landmarks,
            "reason": reason,
            "latency_ms": round((time.monotonic() - t0) * 1000.0, 1),
        }

    def _build_detect_response(
        self,
        bgr: np.ndarray,
        props: list[tuple[int, int, int, int, float, str]],
        landmarks: list[dict[str, Any]],
        scored: list[tuple[float, float, float, int, float]],
        pos_prompts: list[str],
        neg_prompts: list[str],
        *,
        color: str,
        w: int,
        h: int,
        t0: float,
    ) -> dict[str, Any]:
        best: tuple[float, bool, float, float, float, float, int, tuple[int, int, int, int, float, str]] | None = None
        for box, sc in zip(props, scored):
            score, rel_prob, margin, best_neg_idx, sig_prob = sc
            x0, y0, x1, y1, yw_conf, src = box
            if src == "yw" and _is_border_clipped_sofa(pos_prompts, (x0, y0, x1, y1), w):
                continue
            col_ok, _col_ratio = _verify_box_color(bgr, (x0, y0, x1, y1), color)
            if not col_ok:
                continue
            if self._is_siglip:
                if src == "yw":
                    ok = (
                        (sig_prob >= 0.05 and rel_prob >= 0.78 and margin >= 0.012)
                        or (score >= 0.110 and rel_prob >= 0.92 and margin >= 0.028)
                        or (yw_conf >= 0.15 and score >= 0.110 and rel_prob >= 0.90 and margin >= 0.025)
                        or (yw_conf >= 0.50 and score >= 0.110 and rel_prob >= 0.88 and margin >= 0.018)
                        or (yw_conf >= 0.12 and score >= 0.115 and rel_prob >= 0.82 and margin >= 0.022)
                        or (yw_conf >= 0.70 and sig_prob >= 0.08 and rel_prob >= 0.68 and margin >= 0.010)
                        or (yw_conf >= 0.25 and sig_prob >= 0.155 and rel_prob >= 0.69 and margin >= 0.011)
                    )
                elif src == "yw_zoom":
                    ok = (
                        (sig_prob >= 0.06 and rel_prob >= 0.80 and margin >= 0.015)
                        or (yw_conf >= 0.14 and score >= 0.112 and rel_prob >= 0.88 and margin >= 0.024)
                        or (yw_conf >= 0.35 and sig_prob >= 0.10 and rel_prob >= 0.76 and margin >= 0.014)
                    )
                elif src == "hue":
                    ok = sig_prob >= 0.12 and rel_prob >= 0.85 and margin >= 0.020
                elif src == "agnostic":
                    ok = sig_prob >= 0.15 and rel_prob >= 0.90 and margin >= 0.025
                else:
                    ok = sig_prob >= 0.08 and rel_prob >= 0.92 and margin >= 0.025
                rank = (10.0 if ok else 0.0) + sig_prob + 0.5 * rel_prob + 4.0 * margin + 0.3 * yw_conf
            else:
                if src == "yw":
                    if yw_conf >= 0.14:
                        ok = score >= 0.278 and rel_prob >= 0.60 and margin >= 0.010
                    else:
                        ok = score >= 0.290 and rel_prob >= 0.78 and margin >= 0.022
                elif src == "yw_zoom":
                    if yw_conf >= 0.22:
                        ok = score >= 0.278 and rel_prob >= 0.60 and margin >= 0.010
                    elif yw_conf >= 0.14:
                        ok = score >= 0.280 and rel_prob >= 0.65 and margin >= 0.014
                    else:
                        ok = score >= 0.292 and rel_prob >= 0.80 and margin >= 0.024
                elif src == "hue":
                    ok = score >= 0.290 and rel_prob >= 0.78 and margin >= 0.020
                elif src == "agnostic":
                    ok = score >= 0.300 and rel_prob >= 0.85 and margin >= 0.022
                else:
                    ok = score >= 0.305 and rel_prob >= 0.88 and margin >= 0.025
                rank = (10.0 if ok else 0.0) + rel_prob + 4.0 * margin + 0.5 * score + 0.5 * yw_conf
            if best is None or rank > best[0]:
                best = (rank, ok, score, rel_prob, sig_prob, margin, best_neg_idx, box)

        if best is None:
            return self._empty_detect_response(landmarks, reason="color_filtered", t0=t0)

        _rank, detected, score, rel_prob, sig_prob, margin, best_neg_idx, (x0, y0, x1, y1, yw_conf, src) = best
        cx_norm = round(((x0 + x1) * 0.5 / max(1, w)) * 1000.0, 1)
        cy_norm = round(((y0 + y1) * 0.5 / max(1, h)) * 1000.0, 1)
        bbox_area_frac = round(float(max(0, x1 - x0) * max(0, y1 - y0)) / float(max(1, w * h)), 4)
        tight_yw = src in {"yw", "yw_zoom"} and bbox_area_frac <= 0.60
        coarse_match = bool(detected and (src == "tile" or (bbox_area_frac > 0.60 and not tight_yw)))
        reason_tail = f" sig={sig_prob:.3f}" if self._is_siglip else ""
        return {
            "detected": bool(detected),
            "point_norm": [cx_norm, cy_norm] if detected else None,
            "bbox": [x0, y0, x1, y1],
            "bbox_area_frac": bbox_area_frac,
            "coarse_match": coarse_match,
            "yw_conf": round(yw_conf, 4),
            "score": round(score, 4),
            "prob": round(rel_prob, 4),
            "margin": round(margin, 4),
            "landmarks": landmarks,
            "reason": (
                f"{pos_prompts[0]} src={src} s={score:.3f} p={rel_prob:.2f}{reason_tail} "
                f"yw={yw_conf:.2f} m={margin:+.3f} vs {neg_prompts[best_neg_idx]}"
            ),
            "latency_ms": round((time.monotonic() - t0) * 1000.0, 1),
        }

    def _detect_locked(
        self,
        bgr: np.ndarray,
        instruction: str,
        pos_prompts: list[str],
        neg_prompts: list[str],
        yw_classes: list[str],
        det_feats: Any,
        t0: float,
        *,
        multiscale: bool = True,
    ) -> dict[str, Any]:
        h, w = bgr.shape[:2]
        color = _extract_color(instruction)
        if self._yw_graph is not None:
            gpu_rgb_f32 = self._upload_bgr_gpu(bgr)
            props, lm_cands = self._propose_regions_gpu(bgr, gpu_rgb_f32, yw_classes, color=color)
        else:
            gpu_rgb_f32 = None
            props, lm_cands = self._propose_regions(bgr, yw_classes, color=color)

        if multiscale and _is_small_object_query(instruction, yw_classes):
            props = self._augment_small_object_proposals(
                bgr, gpu_rgb_f32, props, lm_cands, yw_classes, color=color
            )

        lm_verify_cands = [c for c in lm_cands if c[4] >= 0.25][:_MAX_LM_VERIFY]
        unique_boxes, box_to_idx = self._collect_unique_boxes(props, lm_verify_cands)
        if not unique_boxes:
            return self._empty_detect_response([], reason="no_proposals", t0=t0)

        if gpu_rgb_f32 is not None and self._clip_graphs:
            if self._is_siglip:
                box_feats = self._encode_gpu_crops(self._gpu_padded_crops(gpu_rgb_f32, unique_boxes, scale=1.18))
            else:
                box_feats = self._fuse_multiscale_feats(
                    self._encode_gpu_crops(self._gpu_multiscale_crops(gpu_rgb_f32, unique_boxes))
                )
        elif self._is_siglip:
            box_feats = self._encode_padded_cpu(bgr, unique_boxes, scale=1.18)
        else:
            box_feats = self._encode_multiscale_cpu(bgr, unique_boxes)
        landmarks = self._verify_landmarks(lm_verify_cands, box_to_idx, box_feats, w=w, h=h)
        if not props:
            return self._empty_detect_response(landmarks, reason="no_proposals", t0=t0)
        prop_feats = box_feats[[box_to_idx[p[:4]] for p in props]]
        scored = self._score_features(prop_feats, det_feats, len(pos_prompts))
        return self._build_detect_response(
            bgr, props, landmarks, scored, pos_prompts, neg_prompts, color=color, w=w, h=h, t0=t0
        )

    def detect(self, bgr: np.ndarray, instruction: str, *, multiscale: bool = True) -> dict[str, Any]:
        t0 = time.monotonic()
        with self._lock:
            pos_prompts, neg_prompts, yw_classes, det_feats, _ = self._get_prompts_and_features(instruction)
            return self._detect_locked(
                bgr, instruction, pos_prompts, neg_prompts, yw_classes, det_feats, t0, multiscale=multiscale
            )

    def value(self, bgr: np.ndarray, instruction: str) -> dict[str, Any]:
        t0 = time.monotonic()
        with self._lock:
            _, _, _, _, val_feats = self._get_prompts_and_features(instruction)
            if self._clip_graphs:
                h, w = bgr.shape[:2]
                gpu_rgb_f32 = self._upload_bgr_gpu(bgr)
                crops_fp16 = (
                    self._gpu_sector_crops(gpu_rgb_f32)
                    if self._is_siglip
                    else self._gpu_clip_crops_batch(gpu_rgb_f32, self._sector_boxes(w, h))
                )
                values_lcr, full_value = self._value_from_features(self._encode_gpu_crops(crops_fp16), val_feats)
            else:
                rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                values_lcr, full_value = self._compute_value_sectors(rgb, val_feats)
        return {
            "values_lcr": values_lcr,
            "full_value": full_value,
            "latency_ms": round((time.monotonic() - t0) * 1000.0, 1),
        }

    def detect_and_value(self, bgr: np.ndarray, instruction: str, *, multiscale: bool = True) -> dict[str, Any]:
        t0 = time.monotonic()
        with self._lock:
            pos_prompts, neg_prompts, yw_classes, det_feats, val_feats = self._get_prompts_and_features(instruction)
            if self._yw_graph is not None and self._clip_graphs:
                h, w = bgr.shape[:2]
                color = _extract_color(instruction)
                gpu_rgb_f32 = self._upload_bgr_gpu(bgr)
                props, lm_cands = self._propose_regions_gpu(bgr, gpu_rgb_f32, yw_classes, color=color)
                if multiscale and _is_small_object_query(instruction, yw_classes):
                    props = self._augment_small_object_proposals(
                        bgr, gpu_rgb_f32, props, lm_cands, yw_classes, color=color
                    )
                lm_verify_cands = [c for c in lm_cands if c[4] >= 0.25][:_MAX_LM_VERIFY]
                unique_boxes, box_to_idx = self._collect_unique_boxes(props, lm_verify_cands)
                if self._is_siglip:
                    crops_prop = self._gpu_padded_crops(gpu_rgb_f32, unique_boxes, scale=1.18)
                    crops_sec = self._gpu_sector_crops(gpu_rgb_f32)
                    n_prop_crops = len(unique_boxes)
                else:
                    crops_prop = self._gpu_multiscale_crops(gpu_rgb_f32, unique_boxes)
                    crops_sec = self._gpu_clip_crops_batch(gpu_rgb_f32, self._sector_boxes(w, h))
                    n_prop_crops = 2 * len(unique_boxes)
                combined_crops = crops_sec if not unique_boxes else self._torch.cat((crops_prop, crops_sec), dim=0)
                all_feats = self._encode_gpu_crops(combined_crops)
                sector_feats = all_feats[n_prop_crops:]
                values_lcr, full_value = self._value_from_features(sector_feats, val_feats)
                if unique_boxes:
                    box_feats = all_feats[:n_prop_crops] if self._is_siglip else self._fuse_multiscale_feats(all_feats[:n_prop_crops])
                    landmarks = self._verify_landmarks(lm_verify_cands, box_to_idx, box_feats, w=w, h=h)
                else:
                    box_feats = None
                    landmarks = []
                if not props or box_feats is None:
                    det = self._empty_detect_response(landmarks, reason="no_proposals", t0=t0)
                else:
                    prop_feats = box_feats[[box_to_idx[p[:4]] for p in props]]
                    scored = self._score_features(prop_feats, det_feats, len(pos_prompts))
                    det = self._build_detect_response(
                        bgr, props, landmarks, scored, pos_prompts, neg_prompts, color=color, w=w, h=h, t0=t0
                    )
            else:
                rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                det = self._detect_locked(
                    bgr, instruction, pos_prompts, neg_prompts, yw_classes, det_feats, t0, multiscale=multiscale
                )
                values_lcr, full_value = self._compute_value_sectors(rgb, val_feats)
        det["values_lcr"] = values_lcr
        det["full_value"] = full_value
        det["latency_ms"] = round((time.monotonic() - t0) * 1000.0, 1)
        return det

    def _encode_crop_images(self, bgr_list: Sequence[np.ndarray]) -> Any:
        if not bgr_list:
            return self._torch.empty((0, self._embed_dim), device=self._device, dtype=self._torch.float32)
        if self._clip_graphs:
            patches = []
            for img in bgr_list:
                gpu_rgb = self._upload_bgr_gpu(img)
                patches.append(
                    self._F.interpolate(
                        gpu_rgb, size=(224, 224), mode="bicubic", align_corners=False, antialias=True
                    ).clamp_(0.0, 1.0)
                )
            stacked = patches[0] if len(patches) == 1 else self._torch.cat(patches, dim=0)
            return self._encode_gpu_crops(((stacked - self._clip_mean) / self._clip_std).half())
        return self._encode_crops([cv2.cvtColor(im, cv2.COLOR_BGR2RGB) for im in bgr_list])

    def _propose_recall_yw_boxes(
        self,
        crop_bgr: np.ndarray,
        yw_classes: list[str],
    ) -> list[tuple[int, int, int, int, float]]:
        """Run fast target-only YOLO-World proposals inside one recalled snapshot."""
        ch, cw = crop_bgr.shape[:2]
        if min(cw, ch) < 120:
            return []
        raw_t: list[tuple[int, int, int, int, float]] = []
        if self._yw_graph is not None:
            gpu_rgb = self._upload_bgr_gpu(crop_bgr)
            ratio, pad_x, pad_y = self._prepare_yw_input_gpu(gpu_rgb)
            with self._torch.no_grad():
                self._yw_graph.replay()
                t_cxywh = self._yw_out_tbox.float().T.cpu().tolist()
                t_conf = self._yw_out_tconf.float().cpu().tolist()
            inv_ratio = 1.0 / ratio
            for (cx, cy, bw_t, bh_t), cv in zip(t_cxywh, t_conf):
                if cv < 0.035:
                    continue
                bx0 = int(round(((cx - 0.5 * bw_t) - pad_x) * inv_ratio))
                by0 = int(round(((cy - 0.5 * bh_t) - pad_y) * inv_ratio))
                bx1 = int(round(((cx + 0.5 * bw_t) - pad_x) * inv_ratio))
                by1 = int(round(((cy + 0.5 * bh_t) - pad_y) * inv_ratio))
                raw_t.append((bx0, by0, bx1, by1, float(cv)))
        elif getattr(self, "_yw", None) is not None:
            all_classes = list(self._active_classes) if getattr(self, "_active_classes", None) else list(yw_classes[:6])
            target_set = {c.lower() for c in yw_classes[:6]}
            res = self._yw.predict(crop_bgr, conf=0.035, verbose=False)[0]
            if res.boxes is not None:
                for box in res.boxes:
                    x1, y1, x2, y2 = (int(round(v)) for v in box.xyxy[0].tolist())
                    yw_conf = float(box.conf[0].item()) if box.conf is not None else 0.0
                    cls_idx = int(box.cls[0].item()) if getattr(box, "cls", None) is not None else -1
                    if 0 <= cls_idx < len(all_classes) and all_classes[cls_idx].lower() in target_set:
                        raw_t.append((x1, y1, x2, y2, yw_conf))
        return self._decode_target_boxes(raw_t, w=cw, h=ch, min_side=8, min_long=12, min_area=110)[:3]

    def verify_crops(
        self,
        crops_bgr: Sequence[np.ndarray],
        instruction: str,
        *,
        fast_only: bool = True,
        include_center_zoom: bool = True,
        recall_mode: bool = False,
    ) -> dict[str, Any]:
        """Batch zero-shot CLIP/SigLIP2 verification for GSMem recalled snapshots/splat views."""
        t0 = time.monotonic()
        if not crops_bgr:
            return {
                "results": [],
                "best_index": None,
                "matched": False,
                "recall_mode": bool(recall_mode),
                "model": self._clip_model_tag,
                "latency_ms": round((time.monotonic() - t0) * 1000.0, 1),
            }
        color = _extract_color(instruction)
        results: list[dict[str, Any] | None] = [None] * len(crops_bgr)
        queued_imgs: list[np.ndarray] = []
        queued_meta: list[tuple[int, str, tuple[int, int, int, int], float]] = []
        shapes: list[tuple[int, int]] = []

        with self._lock:
            pos_prompts, neg_prompts, yw_classes, det_feats, _ = self._get_prompts_and_features(instruction)
            if recall_mode:
                if self._yw_graph is not None:
                    self._fill_yw_txt_slots(yw_classes)
                elif getattr(self, "_yw", None) is not None:
                    all_cls = list(dict.fromkeys([*yw_classes[:6], *self._landmark_classes]))[:_MAX_YW_CLASSES]
                    if tuple(all_cls) != getattr(self, "_active_classes", ()):
                        self._yw.set_classes(all_cls)
                        self._active_classes = tuple(all_cls)

            for idx, crop in enumerate(crops_bgr):
                if crop is None or getattr(crop, "size", 0) == 0:
                    shapes.append((0, 0))
                    results[idx] = {
                        "index": idx,
                        "verdict": "mismatch",
                        "matched": False,
                        "score": 0.0,
                        "prob": 0.0,
                        "margin": -1.0,
                        "reason": "empty crop",
                        "model": self._clip_model_tag,
                        "bbox": None,
                        "sub_bbox": None,
                        "bbox_area_frac": 0.0,
                        "tight_yolo": False,
                        "coarse_match": False,
                        "crop_shape": [0, 0],
                    }
                    continue
                ch, cw = crop.shape[:2]
                shapes.append((ch, cw))
                if not recall_mode:
                    col_ok, col_ratio = _verify_box_color(crop, (0, 0, cw, ch), color)
                    if not col_ok:
                        results[idx] = {
                            "index": idx,
                            "verdict": "mismatch",
                            "matched": False,
                            "score": 0.0,
                            "prob": 0.0,
                            "margin": -1.0,
                            "reason": f"color mismatch: expected {color} ratio={col_ratio:.2f}",
                            "model": self._clip_model_tag,
                            "bbox": None,
                            "sub_bbox": None,
                            "bbox_area_frac": 0.0,
                            "tight_yolo": False,
                            "coarse_match": False,
                            "crop_shape": [ch, cw],
                        }
                        continue
                    queued_imgs.append(_letterbox_square(crop))
                    queued_meta.append((idx, "full", (0, 0, cw, ch), 0.0))
                    if include_center_zoom and min(cw, ch) >= 120:
                        zw = max(64, int(round(cw * 0.62)))
                        zh = max(64, int(round(ch * 0.62)))
                        zx0, zy0 = (cw - zw) // 2, (ch - zh) // 2
                        zbox = (zx0, zy0, zx0 + zw, zy0 + zh)
                        if _verify_box_color(crop, zbox, color)[0]:
                            queued_imgs.append(_letterbox_square(crop[zy0 : zy0 + zh, zx0 : zx0 + zw]))
                            queued_meta.append((idx, "center_zoom", zbox, 0.0))
                else:
                    # Recall mode avoids global color rejection on wide room keyframes so small colored targets surface.
                    added = 0
                    yw_boxes = self._propose_recall_yw_boxes(crop, yw_classes)
                    strong_yw = False
                    for bx0, by0, bx1, by1, yw_conf in yw_boxes:
                        if not _verify_box_color(crop, (bx0, by0, bx1, by1), color)[0]:
                            continue
                        px0, py0, px1, py1 = _padded_square_box((bx0, by0, bx1, by1), cw, ch, 1.18)
                        queued_imgs.append(_letterbox_square(crop[py0:py1, px0:px1]))
                        queued_meta.append((idx, "yw_recall", (bx0, by0, bx1, by1), yw_conf))
                        added += 1
                        if yw_conf >= 0.25:
                            strong_yw = True
                    col_ok, col_ratio = _verify_box_color(crop, (0, 0, cw, ch), color)
                    if col_ok:
                        queued_imgs.append(_letterbox_square(crop))
                        queued_meta.append((idx, "full", (0, 0, cw, ch), 0.0))
                        added += 1
                    if include_center_zoom and min(cw, ch) >= 120:
                        zw = max(64, int(round(cw * 0.55)))
                        zh = max(64, int(round(ch * 0.55)))
                        zx0, zy0 = (cw - zw) // 2, (ch - zh) // 2
                        zbox = (zx0, zy0, zx0 + zw, zy0 + zh)
                        if _verify_box_color(crop, zbox, color)[0]:
                            queued_imgs.append(_letterbox_square(crop[zy0 : zy0 + zh, zx0 : zx0 + zw]))
                            queued_meta.append((idx, "center_zoom", zbox, 0.0))
                            added += 1
                    if not strong_yw and cw >= 240 and ch >= 160:
                        y0_m, y1_m = int(round(0.15 * ch)), int(round(0.90 * ch))
                        for m_name, m_box in (
                            ("left_mid", (0, y0_m, int(round(0.55 * cw)), y1_m)),
                            ("right_mid", (int(round(0.45 * cw)), y0_m, cw, y1_m)),
                        ):
                            if _verify_box_color(crop, m_box, color)[0]:
                                queued_imgs.append(_letterbox_square(crop[m_box[1] : m_box[3], m_box[0] : m_box[2]]))
                                queued_meta.append((idx, m_name, m_box, 0.0))
                                added += 1
                    if added == 0:
                        results[idx] = {
                            "index": idx,
                            "verdict": "mismatch",
                            "matched": False,
                            "score": 0.0,
                            "prob": 0.0,
                            "margin": -1.0,
                            "recall_score": -1.0,
                            "reason": f"color mismatch: expected {color} ratio={col_ratio:.2f}",
                            "model": self._clip_model_tag,
                            "bbox": None,
                            "sub_bbox": None,
                            "bbox_area_frac": 0.0,
                            "tight_yolo": False,
                            "coarse_match": False,
                            "crop_shape": [ch, cw],
                        }

            if queued_imgs:
                feats = self._encode_crop_images(queued_imgs)
                scored = self._score_features(feats, det_feats, len(pos_prompts))
                per_idx: dict[int, list[tuple[str, tuple[int, int, int, int], float, tuple[float, float, float, int, float]]]] = {}
                for (idx, mode, rbox, ywc), sc in zip(queued_meta, scored):
                    per_idx.setdefault(idx, []).append((mode, rbox, ywc, sc))
                for idx, entries in per_idx.items():
                    ch, cw = shapes[idx]
                    frame_area = float(max(1, ch * cw))
                    if not recall_mode:
                        mode_map = {m: (b, sc) for m, b, _y, sc in entries}
                        full_box, full_sc = mode_map["full"]
                        score, rel_prob, margin, best_neg_idx, sig_prob = full_sc
                        win_box = full_box
                        win_mode = "full"
                        sub_note = ""
                        full_matched = (
                            _siglip_verify_match(score, rel_prob, margin, sig_prob)
                            if self._is_siglip
                            else _clip_verify_match(score, rel_prob, margin)
                        )
                        if full_matched:
                            verdict = "match"
                        else:
                            z_entry = mode_map.get("center_zoom")
                            z_matched = False
                            if z_entry is not None:
                                zb, z_sc = z_entry
                                zs, zp, zm, _zn, zsig = z_sc
                                z_matched = (
                                    _siglip_subbox_match("center_zoom", zs, zp, zm, zsig)
                                    if self._is_siglip
                                    else _clip_subbox_match("center_zoom", zs, zp, zm)
                                )
                                if z_matched:
                                    score, rel_prob, margin, best_neg_idx, sig_prob = z_sc
                                    win_box = zb
                                    win_mode = "center_zoom"
                                    verdict = "match"
                                    sub_note = "(zoom)"
                            if not z_matched:
                                if self._is_siglip and rel_prob <= 0.25 and margin <= -0.015:
                                    verdict = "mismatch"
                                elif not self._is_siglip and rel_prob <= 0.30 and margin <= -0.015:
                                    verdict = "mismatch"
                                else:
                                    verdict = "uncertain"
                        win_area = float(max(0, win_box[2] - win_box[0]) * max(0, win_box[3] - win_box[1]))
                        area_frac = round(win_area / frame_area, 4)
                        sig_note = f" sig={sig_prob:.3f}" if self._is_siglip else ""
                        results[idx] = {
                            "index": idx,
                            "verdict": verdict,
                            "matched": verdict == "match",
                            "score": round(score, 4),
                            "prob": round(rel_prob, 4),
                            "margin": round(margin, 4),
                            "reason": (
                                f"clip {verdict}{sub_note}: {pos_prompts[0]} p={rel_prob:.2f}{sig_note} "
                                f"s={score:.3f} m={margin:+.3f} vs {neg_prompts[best_neg_idx]}"
                            ),
                            "model": self._clip_model_tag,
                            "bbox": list(win_box),
                            "sub_bbox": list(win_box) if win_mode != "full" else None,
                            "sub_mode": win_mode,
                            "bbox_area_frac": area_frac,
                            "tight_yolo": False,
                            "coarse_match": bool(verdict == "match" and area_frac > 0.60 and min(cw, ch) >= 360),
                            "crop_shape": [ch, cw],
                        }
                    else:
                        best_cand: tuple[float, bool, str, tuple[int, int, int, int], float, tuple[float, float, float, int, float]] | None = None
                        for mode, rbox, ywc, sc in entries:
                            s_sc, s_prob, s_mar, _s_neg, s_sig = sc
                            ok = _recall_region_match(self._is_siglip, mode, ywc, s_sc, s_prob, s_mar, s_sig)
                            base = s_sig if self._is_siglip else s_sc
                            rank = (10.0 if ok else 0.0) + base + 0.5 * s_prob + 4.0 * s_mar + 0.3 * ywc
                            if best_cand is None or rank > best_cand[0]:
                                best_cand = (rank, ok, mode, rbox, ywc, sc)
                        assert best_cand is not None
                        rank, ok, win_mode, win_box, _ywc, sc = best_cand
                        score, rel_prob, margin, best_neg_idx, sig_prob = sc
                        if ok:
                            verdict = "match"
                        elif self._is_siglip and rel_prob <= 0.25 and margin <= -0.015:
                            verdict = "mismatch"
                        elif not self._is_siglip and rel_prob <= 0.30 and margin <= -0.015:
                            verdict = "mismatch"
                        else:
                            verdict = "uncertain"
                        win_area = float(max(0, win_box[2] - win_box[0]) * max(0, win_box[3] - win_box[1]))
                        area_frac = round(win_area / frame_area, 4)
                        tight_yolo = bool(win_mode == "yw_recall" and area_frac <= 0.60)
                        sig_note = f" sig={sig_prob:.3f}" if self._is_siglip else ""
                        mode_tag = f"({win_mode})" if win_mode != "full" else ""
                        results[idx] = {
                            "index": idx,
                            "verdict": verdict,
                            "matched": verdict == "match",
                            "score": round(score, 4),
                            "prob": round(rel_prob, 4),
                            "margin": round(margin, 4),
                            "recall_score": round(rank - (10.0 if ok else 0.0), 4),
                            "reason": (
                                f"recall {verdict}{mode_tag}: {pos_prompts[0]} p={rel_prob:.2f}{sig_note} "
                                f"s={score:.3f} m={margin:+.3f} vs {neg_prompts[best_neg_idx]}"
                            ),
                            "model": self._clip_model_tag,
                            "bbox": list(win_box),
                            "sub_bbox": list(win_box) if win_mode != "full" else None,
                            "sub_mode": win_mode,
                            "bbox_area_frac": area_frac,
                            "tight_yolo": tight_yolo,
                            "coarse_match": bool(verdict == "match" and not tight_yolo and area_frac > 0.60),
                            "crop_shape": [ch, cw],
                        }

        if not fast_only and not recall_mode:
            for idx, crop in enumerate(crops_bgr):
                cur = results[idx]
                if cur is not None and not cur.get("matched") and crop is not None and getattr(crop, "size", 0) > 0:
                    refined = self.verify(crop, instruction)
                    refined["index"] = idx
                    refined["matched"] = refined.get("verdict") == "match"
                    results[idx] = refined

        final_results = [r for r in results if r is not None]
        best_idx: int | None = None
        best_rank = -1e9
        for item in final_results:
            if item.get("verdict") != "match":
                continue
            rank = float(item["score"]) + 0.5 * float(item["prob"]) + 4.0 * float(item["margin"])
            if rank > best_rank:
                best_rank = rank
                best_idx = int(item["index"])
        return {
            "results": final_results,
            "best_index": best_idx,
            "matched": best_idx is not None,
            "recall_mode": bool(recall_mode),
            "model": self._clip_model_tag,
            "latency_ms": round((time.monotonic() - t0) * 1000.0, 1),
        }

    def verify(
        self,
        crop_bgr: np.ndarray,
        instruction: str,
        *,
        fast_only: bool = False,
        recall_mode: bool = False,
    ) -> dict[str, Any]:
        if fast_only or recall_mode:
            batch = self.verify_crops([crop_bgr], instruction, fast_only=True, recall_mode=recall_mode)
            item = dict(batch["results"][0])
            item["latency_ms"] = batch["latency_ms"]
            return item
        t0 = time.monotonic()
        h, w = crop_bgr.shape[:2]
        color = _extract_color(instruction)
        col_ok, col_ratio = _verify_box_color(crop_bgr, (0, 0, w, h), color)
        can_refine = min(w, h) >= 96
        if not col_ok:
            color_rejection = {
                "verdict": "mismatch",
                "score": 0.0,
                "prob": 0.0,
                "margin": -1.0,
                "reason": f"color mismatch: expected {color} ratio={col_ratio:.2f}",
                "model": self._clip_model_tag,
                "bbox": None,
                "sub_bbox": None,
                "sub_mode": "color_mismatch",
                "bbox_area_frac": 0.0,
                "tight_yolo": False,
                "coarse_match": False,
                "crop_shape": [h, w],
                "latency_ms": round((time.monotonic() - t0) * 1000.0, 1),
            }
            if not can_refine:
                return color_rejection
        sub_note = ""
        matched_sub_box: tuple[int, int, int, int] | None = None
        matched_sub_mode = ""
        score, rel_prob, margin, best_neg_idx, sig_prob = 0.0, 0.0, -1.0, 0, 0.0
        with self._lock:
            pos_prompts, neg_prompts, yw_classes, det_feats, _ = self._get_prompts_and_features(instruction)
            # A wide context crop can dilute the requested color. Only an independently
            # localized, color-checked proposal can recover a rejected full crop.
            if col_ok:
                sq_bgr = _letterbox_square(crop_bgr)
                sh, sw = sq_bgr.shape[:2]
                inner = (
                    (int(round(0.075 * sw)), int(round(0.075 * sh)), int(round(0.925 * sw)), int(round(0.925 * sh)))
                    if sw >= 16 and sh >= 16
                    else (0, 0, sw, sh)
                )
                if self._clip_graphs:
                    gpu_rgb_f32 = self._upload_bgr_gpu(sq_bgr)
                    if self._is_siglip:
                        feats = self._encode_gpu_crops(self._gpu_padded_crops(gpu_rgb_f32, [(0, 0, sw, sh)], scale=1.0))
                    else:
                        feats = self._fuse_multiscale_feats(
                            self._encode_gpu_crops(self._gpu_multiscale_crops(gpu_rgb_f32, [inner]))
                        )
                elif self._is_siglip:
                    feats = self._encode_padded_cpu(sq_bgr, [(0, 0, sw, sh)], scale=1.0)
                else:
                    feats = self._encode_multiscale_cpu(sq_bgr, [inner])
                score, rel_prob, margin, best_neg_idx, sig_prob = self._score_features(
                    feats, det_feats, len(pos_prompts)
                )[0]

            if not col_ok:
                verdict = "mismatch"
            elif self._is_siglip:
                if _siglip_verify_match(score, rel_prob, margin, sig_prob):
                    verdict = "match"
                elif rel_prob <= 0.25 and margin <= -0.015:
                    verdict = "mismatch"
                else:
                    verdict = "uncertain"
            elif _clip_verify_match(score, rel_prob, margin):
                verdict = "match"
            elif rel_prob <= 0.30 and margin <= -0.015:
                verdict = "mismatch"
            else:
                verdict = "uncertain"

            if verdict == "match" and min(w, h) >= 240 and (
                self._yw_graph is not None or getattr(self, "_yw", None) is not None
            ):
                # Snap large full-crop matches onto a tight YOLO target box for accurate 3D depth checks.
                if self._yw_graph is not None:
                    self._fill_yw_txt_slots(yw_classes)
                elif getattr(self, "_yw", None) is not None:
                    all_cls = list(dict.fromkeys([*yw_classes[:6], *self._landmark_classes]))[:_MAX_YW_CLASSES]
                    if tuple(all_cls) != getattr(self, "_active_classes", ()):
                        self._yw.set_classes(all_cls)
                        self._active_classes = tuple(all_cls)
                area = float(max(1, w * h))
                for bx0, by0, bx1, by1, yw_conf in self._propose_recall_yw_boxes(crop_bgr, yw_classes):
                    if yw_conf < 0.08:
                        continue
                    if _is_border_clipped_sofa(pos_prompts, (bx0, by0, bx1, by1), w):
                        continue
                    if float(max(0, bx1 - bx0) * max(0, by1 - by0)) / area > 0.60:
                        continue
                    if not _verify_box_color(crop_bgr, (bx0, by0, bx1, by1), color)[0]:
                        continue
                    matched_sub_box = (bx0, by0, bx1, by1)
                    matched_sub_mode = "regular"
                    break

            if verdict != "match" and can_refine:
                orig_gpu = self._upload_bgr_gpu(crop_bgr) if (self._yw_graph is not None or self._clip_graphs) else None
                if self._yw_graph is not None and orig_gpu is not None:
                    props, _lm = self._propose_regions_gpu(crop_bgr, orig_gpu, yw_classes, color=color)
                else:
                    props, _lm = self._propose_regions(crop_bgr, yw_classes, color=color)
                if _is_small_object_query(instruction, yw_classes):
                    props = self._augment_small_object_proposals(
                        crop_bgr, orig_gpu, props, _lm, yw_classes, color=color
                    )
                area = float(max(1, w * h))
                fg_boxes: list[tuple[int, int, int, int, float, str]] = []
                for bx0, by0, bx1, by1, yw_conf, src in props:
                    if src not in {"yw", "yw_zoom"} or yw_conf < 0.04:
                        continue
                    if _is_border_clipped_sofa(pos_prompts, (bx0, by0, bx1, by1), w):
                        continue
                    bw_s, bh_s = bx1 - bx0, by1 - by0
                    is_small = (bw_s * bh_s) / area < 0.04 and max(bw_s / max(1, w), bh_s / max(1, h)) < 0.22
                    if is_small:
                        if _is_centered_small_subbox(bx0, by0, bx1, by1, yw_conf, w, h):
                            mode = "small_center"
                        elif _is_centered_small_subbox(bx0, by0, bx1, by1, yw_conf, w, h, min_yw=0.04):
                            mode = "small_center_low_yw"
                        else:
                            continue
                    elif yw_conf < 0.18:
                        mode = "low_yw_large"
                    else:
                        mode = "regular"
                    if not _verify_box_color(crop_bgr, (bx0, by0, bx1, by1), color)[0]:
                        continue
                    fg_boxes.append((bx0, by0, bx1, by1, yw_conf, mode))
                fg_boxes = fg_boxes[:7]
                if col_ok and min(w, h) >= 160 and not any(b[4] >= 0.35 for b in fg_boxes):
                    zoom_scales = (0.55, 0.38) if min(w, h) >= 260 else (0.55,)
                    for z_frac in zoom_scales:
                        zw = max(64, int(round(w * z_frac)))
                        zh = max(64, int(round(h * z_frac)))
                        zx0 = (w - zw) // 2
                        zy0 = (h - zh) // 2
                        zx1 = zx0 + zw
                        zy1 = zy0 + zh
                        if _verify_box_color(crop_bgr, (zx0, zy0, zx1, zy1), color)[0]:
                            fg_boxes.append((zx0, zy0, zx1, zy1, 0.0, "center_zoom"))
                    # Shifted horizontal sub-crops recover close-up off-center objects (e.g. backpack on table edge).
                    if w >= 260 and h >= 200:
                        y0_s, y1_s = int(round(0.15 * h)), int(round(0.88 * h))
                        for sx0, sx1 in ((0, int(round(0.55 * w))), (int(round(0.45 * w)), w)):
                            if _verify_box_color(crop_bgr, (sx0, y0_s, sx1, y1_s), color)[0]:
                                fg_boxes.append((sx0, y0_s, sx1, y1_s, 0.0, "center_zoom"))
                if fg_boxes:
                    sub_coords = [b[:4] for b in fg_boxes]
                    if self._clip_graphs and orig_gpu is not None:
                        if self._is_siglip:
                            sub_feats = self._encode_gpu_crops(self._gpu_padded_crops(orig_gpu, sub_coords, scale=1.18))
                        else:
                            sub_feats = self._fuse_multiscale_feats(
                                self._encode_gpu_crops(self._gpu_multiscale_crops(orig_gpu, sub_coords))
                            )
                    elif self._is_siglip:
                        sub_feats = self._encode_padded_cpu(crop_bgr, sub_coords, scale=1.18)
                    else:
                        sub_feats = self._encode_multiscale_cpu(crop_bgr, sub_coords)
                    sub_scored = self._score_features(sub_feats, det_feats, len(pos_prompts))
                    best_sub: tuple[float, tuple[float, float, float, int, float], tuple[int, int, int, int], str] | None = None
                    for (x0, y0, x1, y1, yw_conf, mode), sc in zip(fg_boxes, sub_scored):
                        s_sc, s_prob, s_mar, _s_neg, s_sig = sc
                        matched = (
                            _siglip_subbox_match(mode, s_sc, s_prob, s_mar, s_sig)
                            if self._is_siglip
                            else _clip_subbox_match(mode, s_sc, s_prob, s_mar)
                        )
                        if not matched:
                            continue
                        base_rank = s_sig if self._is_siglip else s_sc
                        rank = base_rank + 0.5 * s_prob + 4.0 * s_mar + 0.3 * yw_conf
                        if best_sub is None or rank > best_sub[0]:
                            best_sub = (rank, sc, (x0, y0, x1, y1), mode)
                    if best_sub is not None:
                        score, rel_prob, margin, best_neg_idx, sig_prob = best_sub[1]
                        matched_sub_box = best_sub[2]
                        matched_sub_mode = best_sub[3]
                        verdict = "match"
                        sub_note = "(sub)"
                if not col_ok and matched_sub_box is None:
                    color_rejection["latency_ms"] = round((time.monotonic() - t0) * 1000.0, 1)
                    return color_rejection
        win_box = list(matched_sub_box) if matched_sub_box is not None else [0, 0, w, h]
        win_area = float(max(0, win_box[2] - win_box[0]) * max(0, win_box[3] - win_box[1]))
        bbox_area_frac = round(win_area / float(max(1, w * h)), 4)
        tight_yolo = bool(
            matched_sub_box is not None
            and matched_sub_mode in {"regular", "low_yw_large", "small_center", "small_center_low_yw"}
            and bbox_area_frac <= 0.60
        )
        coarse_match = bool(
            verdict == "match"
            and not tight_yolo
            and bbox_area_frac > 0.60
            and (matched_sub_box is not None or min(w, h) >= 360)
        )
        sig_note = f" sig={sig_prob:.3f}" if self._is_siglip else ""
        return {
            "verdict": verdict,
            "score": round(score, 4),
            "prob": round(rel_prob, 4),
            "margin": round(margin, 4),
            "reason": (
                f"clip {verdict}{sub_note}: {pos_prompts[0]} p={rel_prob:.2f}{sig_note} "
                f"s={score:.3f} m={margin:+.3f} vs {neg_prompts[best_neg_idx]}"
            ),
            "model": self._clip_model_tag,
            "bbox": win_box,
            "sub_bbox": list(matched_sub_box) if matched_sub_box is not None else None,
            "sub_mode": matched_sub_mode or "full",
            "bbox_area_frac": bbox_area_frac,
            "tight_yolo": tight_yolo,
            "coarse_match": coarse_match,
            "crop_shape": [h, w],
            "latency_ms": round((time.monotonic() - t0) * 1000.0, 1),
        }

    def room_prior(self, instruction: str) -> dict[str, Any]:
        """Compute zero-shot CLIP/SigLIP2 room affinity deltas for any object query."""
        t0 = time.monotonic()
        key = str(instruction or "").strip().lower()
        with self._lock:
            cached = self._room_prior_cache.get(key)
            if cached is not None:
                return {
                    "priors": dict(cached),
                    "model": self._clip_model_tag,
                    "latency_ms": round((time.monotonic() - t0) * 1000.0, 1),
                }
            _pos_prompts, _negs, yw_classes, _det_feats, _val_feats = self._get_prompts_and_features(instruction)
            head_txt = yw_classes[0] if yw_classes else _extract_head_phrase(instruction.replace("_", " "))
            q_phrases = [
                f"a photo of {_article(head_txt)} {head_txt}",
                f"an indoor room containing {_article(head_txt)} {head_txt}",
            ]
            with self._torch.no_grad():
                toks = self._tokenizer(q_phrases).to(self._device)
                q_feats = self._clip.encode_text(toks).float()
                q_feats = q_feats / q_feats.norm(dim=-1, keepdim=True)
                q_feat = q_feats.mean(dim=0)
                q_feat = q_feat / q_feat.norm(dim=-1, keepdim=True)
            sims = (self._room_feats @ q_feat).float().cpu().tolist()
            priors = _normalize_room_priors(self._room_names, sims)
            if len(self._room_prior_cache) > 128:
                self._room_prior_cache.clear()
            self._room_prior_cache[key] = priors
        return {
            "priors": dict(priors),
            "model": self._clip_model_tag,
            "latency_ms": round((time.monotonic() - t0) * 1000.0, 1),
        }


class _FastVisionServer(ThreadingHTTPServer):
    daemon_threads = True
    # Avoid Windows SO_REUSEADDR dual-bind port hijacking across sequential episodes.
    allow_reuse_address = os.name != "nt"


def make_handler(engine: Any):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def setup(self) -> None:
            super().setup()
            try:
                self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass

        def log_message(self, format: str, *args: Any) -> None:
            return

        def _send_json(self, status: int, payload: dict[str, Any]) -> None:
            body = json.dumps(payload).encode("utf-8")
            try:
                self.send_response(status)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                return

        def do_GET(self) -> None:
            if self.path == "/health":
                self._send_json(
                    200,
                    {
                        "ok": True,
                        "device": getattr(engine, "_device", "cpu"),
                        "clip_model": getattr(engine, "_clip_model_tag", ""),
                        "landmark_profile": getattr(engine, "_landmark_profile", ""),
                    },
                )
                return
            self._send_json(404, {"error": "not_found"})

        def do_POST(self) -> None:
            try:
                length = int(self.headers.get("Content-Length", "0"))
                raw_body = self.rfile.read(length)
                if self.path in {"/detect_raw", "/value_raw", "/detect_and_value_raw", "/verify_raw"}:
                    inst = urllib.parse.unquote(str(self.headers.get("X-Instruction") or ""))
                    bgr = _decode_raw_bgr(raw_body, str(self.headers.get("X-Shape") or ""))
                    if self.path == "/detect_raw":
                        self._send_json(200, engine.detect(bgr, inst))
                    elif self.path == "/value_raw":
                        self._send_json(200, engine.value(bgr, inst))
                    elif self.path == "/detect_and_value_raw":
                        self._send_json(200, engine.detect_and_value(bgr, inst))
                    else:
                        fast_only = str(self.headers.get("X-Fast-Only") or "").strip().lower() in {"1", "true", "yes"}
                        recall_mode = str(self.headers.get("X-Recall-Mode") or "").strip().lower() in {"1", "true", "yes"}
                        if recall_mode:
                            res = engine.verify(bgr, inst, fast_only=True, recall_mode=True)
                        elif fast_only:
                            res = engine.verify(bgr, inst, fast_only=True)
                        else:
                            res = engine.verify(bgr, inst)
                        self._send_json(200, res)
                    return
                if self.path in {"/detect_bin", "/value_bin", "/detect_and_value_bin", "/verify_bin"}:
                    inst = urllib.parse.unquote(str(self.headers.get("X-Instruction") or ""))
                    bgr = _decode_image_bytes(raw_body)
                    if self.path == "/detect_bin":
                        self._send_json(200, engine.detect(bgr, inst))
                    elif self.path == "/value_bin":
                        self._send_json(200, engine.value(bgr, inst))
                    elif self.path == "/detect_and_value_bin":
                        self._send_json(200, engine.detect_and_value(bgr, inst))
                    else:
                        fast_only = str(self.headers.get("X-Fast-Only") or "").strip().lower() in {"1", "true", "yes"}
                        recall_mode = str(self.headers.get("X-Recall-Mode") or "").strip().lower() in {"1", "true", "yes"}
                        if recall_mode:
                            res = engine.verify(bgr, inst, fast_only=True, recall_mode=True)
                        elif fast_only:
                            res = engine.verify(bgr, inst, fast_only=True)
                        else:
                            res = engine.verify(bgr, inst)
                        self._send_json(200, res)
                    return
                payload = json.loads(raw_body.decode("utf-8"))
                inst = str(payload.get("instruction") or "")
                if self.path == "/detect":
                    bgr = _decode_image_b64(str(payload["image_b64"]))
                    self._send_json(200, engine.detect(bgr, inst))
                    return
                if self.path == "/value":
                    bgr = _decode_image_b64(str(payload["image_b64"]))
                    self._send_json(200, engine.value(bgr, inst))
                    return
                if self.path == "/detect_and_value":
                    bgr = _decode_image_b64(str(payload["image_b64"]))
                    self._send_json(200, engine.detect_and_value(bgr, inst))
                    return
                if self.path == "/verify":
                    bgr = _decode_image_b64(str(payload["crop_b64"]))
                    if payload.get("recall_mode"):
                        res = engine.verify(bgr, inst, fast_only=True, recall_mode=True)
                    elif payload.get("fast_only"):
                        res = engine.verify(bgr, inst, fast_only=True)
                    else:
                        res = engine.verify(bgr, inst)
                    self._send_json(200, res)
                    return
                if self.path == "/verify_crops":
                    raw_list = payload.get("crops_b64")
                    if not isinstance(raw_list, list):
                        raise ValueError("crops_b64 must be a list")
                    crops = [_decode_image_b64(str(item)) for item in raw_list[:16]]
                    fast_only = bool(payload.get("fast_only", True))
                    recall_mode = bool(payload.get("recall_mode", False))
                    if recall_mode:
                        res = engine.verify_crops(crops, inst, fast_only=fast_only, recall_mode=True)
                    else:
                        res = engine.verify_crops(crops, inst, fast_only=fast_only)
                    self._send_json(200, res)
                    return
                if self.path == "/room_prior":
                    self._send_json(200, engine.room_prior(inst))
                    return
                self._send_json(404, {"error": "not_found"})
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                return
            except Exception as exc:
                logger.warning("FastVision request %s failed: %s: %s", self.path, type(exc).__name__, exc)
                self._send_json(400, {"error": f"{type(exc).__name__}: {exc}"})

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=18765)
    parser.add_argument("--weights", type=Path, default=None)
    parser.add_argument("--landmark-profile", choices=("indoor", "industrial", "campus", "office_floor"), default="indoor")
    parser.add_argument("--clip-model", choices=("auto", "siglip2", "clip"), default="auto")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="[%(levelname)s] %(name)s: %(message)s")
    profile_map = {
        "indoor": _LANDMARK_CLASSES,
        "industrial": _INDUSTRIAL_LANDMARK_CLASSES,
        "campus": _CAMPUS_LANDMARK_CLASSES,
        "office_floor": _OFFICE_3000M2_LANDMARK_CLASSES,
    }
    landmark_classes = profile_map[args.landmark_profile]
    engine = FastVisionEngine(
        weights_path=args.weights,
        landmark_classes=landmark_classes,
        clip_model=args.clip_model,
    )
    engine._landmark_profile = args.landmark_profile
    server = _FastVisionServer((args.host, args.port), make_handler(engine))
    logger.info("FastVisionServer listening on http://%s:%d", args.host, args.port)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
