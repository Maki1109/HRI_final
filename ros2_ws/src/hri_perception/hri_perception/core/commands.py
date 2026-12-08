"""Hiểu lệnh nói (PER.08) – ánh xạ câu nói (tiếng Việt / tiếng Anh) sang ý định. Không phụ thuộc ROS.

Bộ nhận dạng giọng nói (Vosk/Whisper) chỉ trả về văn bản; module này quyết định ý định bằng từ khoá, có:
  - chuẩn hoá: chữ thường, bỏ dấu tiếng Việt (ASR đôi khi bỏ/sai dấu), bỏ dấu câu;
  - wake word tuỳ chọn ("con sen", "robot", ...): nếu require_wake_word=True thì câu phải chứa wake word;
  - tham số: FIND_PACKAGE kèm tên kiện hàng (jetson, raspberry, ...).
"""
from __future__ import annotations

import re
import unicodedata
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

WAKE_WORDS = ['con sen', 'robot', 'ro bot', 'turtlebot', 'hey robot']

# (intent, danh sách cụm từ – đã bỏ dấu). Thứ tự = độ ưu tiên (STOP trước hết để an toàn).
INTENT_PHRASES: List[Tuple[str, List[str]]] = [
    # "đúng rồi" và "dừng" giống nhau sau khi bỏ dấu ("dung") -> xét cụm "dung roi" trước
    ('confirm', ['dung roi', 'dung vay', 'chinh xac']),
    ('stop', ['dung lai', 'dung', 'stop', 'khoan', 'thoi', 'halt', 'dung ngay']),
    ('cancel', ['huy', 'huy bo', 'cancel', 'bo qua']),
    ('come_here', ['den day', 'lai day', 'qua day', 'toi day', 'come here', 'come to me', 'den cho toi',
                   'lai gan', 'ra day', 'toi gan']),
    ('find_package', ['tim', 'di tim', 'kiem', 'find', 'look for', 'search']),
    ('resume', ['tiep tuc', 'di tiep', 'continue', 'resume', 'lam tiep']),
    ('go_home', ['ve tram', 've dock', 've cho cu', 'go home', 'quay ve', 've nha', 'sac pin']),
    ('confirm', ['dung roi', 'ok', 'oke', 'dong y', 'xac nhan', 'yes', 'cam on', 'thank']),
]

PACKAGES: Dict[str, List[str]] = {
    'jetson': ['jetson', 'jet son', 'gietson', 'nvidia', 'may tinh jetson'],
    'raspberry': ['raspberry', 'ras be ri', 'pi'],
    'arduino': ['arduino'],
    'lidar': ['lidar', 'li da', 'cam bien'],
}

# Lệnh ngắn kiểu "dừng" dễ bị nhầm trong câu dài ("đừng dừng lại ở đó") – chỉ khớp nguyên từ.
_WORD_ONLY = {'dung', 'tim', 'kiem', 'ok', 'oke', 'pi', 'huy', 'thoi', 'khoan', 'yes'}


def normalize(text: str) -> str:
    t = unicodedata.normalize('NFD', text.lower())
    t = ''.join(ch for ch in t if unicodedata.category(ch) != 'Mn')
    t = t.replace('đ', 'd')
    t = re.sub(r'[^a-z0-9 ]+', ' ', t)
    return re.sub(r'\s+', ' ', t).strip()


def _contains(norm: str, phrase: str) -> bool:
    if phrase in _WORD_ONLY or ' ' not in phrase:
        return re.search(rf'(^| ){re.escape(phrase)}( |$)', norm) is not None
    return phrase in norm


@dataclass
class ParsedCommand:
    intent: str
    target: str = ''
    confidence: float = 1.0
    raw_text: str = ''
    wake_word: bool = False


def parse_command(text: str, require_wake_word: bool = False,
                  wake_words: Optional[List[str]] = None) -> Optional[ParsedCommand]:
    """Trả về ParsedCommand hoặc None nếu không hiểu / thiếu wake word."""
    norm = normalize(text)
    if not norm:
        return None
    wake = any(_contains(norm, w) for w in (wake_words or WAKE_WORDS))
    if require_wake_word and not wake:
        return None
    # "đừng" (dung, sau khi bỏ dấu) trùng "dừng": nếu câu là phủ định "đừng ... nữa" vẫn coi là dừng – an toàn
    for intent, phrases in INTENT_PHRASES:
        hit = [ph for ph in phrases if _contains(norm, ph)]
        if not hit:
            continue
        target = ''
        if intent == 'find_package':
            target = _find_package(norm)
            if not target:
                # "tìm" mà không nói tên gì: nếu có từ "kiện hàng"/"thùng" thì tìm kiện mặc định
                if any(_contains(norm, w) for w in ['kien hang', 'thung', 'hop', 'package', 'box']):
                    target = 'jetson'
                else:
                    continue
        conf = 0.9 if len(max(hit, key=len)) > 4 else 0.7
        if wake:
            conf = min(1.0, conf + 0.1)
        return ParsedCommand(intent, target, conf, text, wake)
    return None


def _find_package(norm: str) -> str:
    for name, aliases in PACKAGES.items():
        if any(_contains(norm, a) for a in aliases):
            return name
    return ''
