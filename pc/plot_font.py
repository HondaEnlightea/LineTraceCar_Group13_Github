# coding: UTF-8
"""
PC 側作図スクリプト共通の日本語フォント検出・設定ユーティリティ。
"""

import warnings

from matplotlib import font_manager
import matplotlib.pyplot as plt

JAPANESE_FONT_CANDIDATES = (
    'Meiryo',
    'Yu Gothic',
    'BIZ UDGothic',
    'MS Gothic',
    'Hiragino Sans',
    'Hiragino Kaku Gothic ProN',
    'Noto Sans CJK JP',
    'Noto Sans JP',
    'IPAexGothic',
    'IPAGothic',
    'TakaoGothic',
    'VL Gothic',
)

_CACHED_JAPANESE_FONTS = None


def detect_japanese_fonts(ttflist=None):
    """利用可能な日本語フォント候補を優先順のリストで返す。"""
    global _CACHED_JAPANESE_FONTS
    if ttflist is None and _CACHED_JAPANESE_FONTS is not None:
        return list(_CACHED_JAPANESE_FONTS)

    entries = font_manager.fontManager.ttflist if ttflist is None else ttflist
    available = {getattr(font, 'name', font) for font in entries}
    matched = [name for name in JAPANESE_FONT_CANDIDATES if name in available]

    if ttflist is None:
        _CACHED_JAPANESE_FONTS = tuple(matched)
    return matched


def configure_japanese_font(warn_if_missing=True, ttflist=None):
    """日本語描画用に Matplotlib のフォント設定を行い、最優先フォント名を返す。"""
    plt.rcParams['axes.unicode_minus'] = False
    matched = detect_japanese_fonts(ttflist=ttflist)
    if matched:
        existing = list(plt.rcParams.get('font.sans-serif', []))
        plt.rcParams['font.family'] = 'sans-serif'
        plt.rcParams['font.sans-serif'] = matched + [
            name for name in existing if name not in matched
        ]
        return matched[0]

    if warn_if_missing:
        warnings.warn(
            '日本語フォントが見つかりません（候補: {}）。既定フォントで描画します。'.format(
                ', '.join(JAPANESE_FONT_CANDIDATES)
            ),
            UserWarning,
            stacklevel=2,
        )
    return None
