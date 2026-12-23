"""개발용 도구가 함께 쓰는 것."""
import argparse


def channel_list(cfg):
    """--channels 값을 채널 목록으로 바꾸는 argparse type."""
    def parse(text):
        names = list(dict.fromkeys(n.strip() for n in text.split(",") if n.strip()))
        wrong = [n for n in names if n not in cfg["CHANNELS"]]
        if wrong or not names:
            raise argparse.ArgumentTypeError(
                f"없는 채널: {', '.join(wrong) or '(비어 있음)'}. 가능한 채널: {', '.join(cfg['CHANNELS'])}")
        return names
    return parse
