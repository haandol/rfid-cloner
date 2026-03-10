#!/usr/bin/env python3
"""
MIFARE Classic magic card classifier (RC522).

분류 기준(경험적):
- Gen1a: HALT -> 0x40(7bit) -> 0x43 백도어 응답
- Gen1 (unlock-40 type): HALT -> 0x40(7bit) 후 block0 raw read/write 가능
- Gen2 / CUID (direct-write type): 표준 인증 + WriteTag(0, ...) direct write 가능

주의:
- --probe-write 사용 시 block0에 "동일 데이터"를 다시 쓰는 비파괴 테스트를 수행한다.
- 카드/펌웨어에 따라 동작이 혼합(hybrid)일 수 있어 결과는 "추정"이다.
"""

import argparse
import time

from rfid_clone_v2 import (
    _append_crc,
    authenticate,
    connect,
    detect_gen1a,
    format_hex,
    init_reader,
    read_block0_gen1a,
    stop_auth,
    _halt_card,
    _rc522_transceive,
)


def reselect(reader, expected_uid=None, retries=6):
    stop_auth(reader)
    time.sleep(0.02)
    for _ in range(retries):
        status, _ = reader.Request(reader.PICC_REQIDL)
        if status != reader.MI_OK:
            time.sleep(0.02)
            continue
        status, uid = reader.Anticoll()
        if status != reader.MI_OK or not uid:
            time.sleep(0.02)
            continue
        if expected_uid is not None and uid != expected_uid:
            time.sleep(0.02)
            continue
        reader.SelectTag(uid)
        return uid
    return None


def read_block0_std(reader, uid):
    if not authenticate(reader, uid, 0):
        return None
    data = reader.ReadTag(0)
    stop_auth(reader)
    return data if data else None


def probe_write_block0_std(reader, uid, data):
    """표준 인증 + WriteTag로 block0 동일 데이터 재기록 가능 여부."""
    try:
        if not authenticate(reader, uid, 0):
            return False
        reader.WriteTag(0, data)
        if not authenticate(reader, uid, 0):
            return False
        verify = reader.ReadTag(0)
        return bool(verify and verify == data)
    finally:
        stop_auth(reader)


def read_block0_unlock40(reader):
    """Gen1(40 only) 스타일 raw read."""
    _halt_card(reader)
    time.sleep(0.01)

    status, _, _ = _rc522_transceive(reader, [0x40], bits=7)
    if status != reader.MI_OK:
        return None

    status, back_data, _ = _rc522_transceive(reader, _append_crc(reader, [0x30, 0x00]))
    if status != reader.MI_OK or not back_data:
        return None
    return back_data[:16]


def probe_write_block0_unlock40(reader, data):
    """Gen1(40 only) 스타일 raw write로 block0 동일 데이터 재기록 가능 여부."""
    _halt_card(reader)
    time.sleep(0.01)

    status, _, _ = _rc522_transceive(reader, [0x40], bits=7)
    if status != reader.MI_OK:
        return False

    status, back_data, _ = _rc522_transceive(reader, _append_crc(reader, [0xA0, 0x00]))
    if status != reader.MI_OK or not back_data or back_data[0] != 0x0A:
        return False

    status, back_data, _ = _rc522_transceive(reader, _append_crc(reader, data))
    if status != reader.MI_OK or not back_data or back_data[0] != 0x0A:
        return False

    verify = read_block0_unlock40(reader)
    return bool(verify and verify == data)


def classify(reader, uid, probe_write=False):
    result = {
        "uid": uid,
        "uid_hex": format_hex(uid),
        "gen1a_backdoor": False,
        "unlock40_read": False,
        "std_auth_block0": False,
        "std_read_block0": False,
        "std_direct_write_block0": None,
        "unlock40_write_block0": None,
        "card_type": "unknown",
        "reason": "",
    }

    # 1) Gen1a 감지
    gen1a = detect_gen1a(reader)
    result["gen1a_backdoor"] = bool(gen1a)
    reselect(reader, expected_uid=uid)

    # 2) 읽기 가능성 점검
    b0_std = read_block0_std(reader, uid)
    result["std_auth_block0"] = b0_std is not None
    result["std_read_block0"] = b0_std is not None
    reselect(reader, expected_uid=uid)

    b0_unlock40 = read_block0_unlock40(reader)
    result["unlock40_read"] = b0_unlock40 is not None
    reselect(reader, expected_uid=uid)

    # 3) 기준 block0 확보
    b0 = b0_std or b0_unlock40 or read_block0_gen1a(reader)
    reselect(reader, expected_uid=uid)

    # 4) write probe (선택)
    if probe_write and b0 is not None:
        result["std_direct_write_block0"] = probe_write_block0_std(reader, uid, b0)
        reselect(reader, expected_uid=uid)
        result["unlock40_write_block0"] = probe_write_block0_unlock40(reader, b0)
        reselect(reader, expected_uid=uid)

    # 5) 판정
    std_wr = result["std_direct_write_block0"]
    u40_wr = result["unlock40_write_block0"]

    if gen1a:
        result["card_type"] = "gen1a"
        result["reason"] = "0x40(7bit)+0x43 백도어 응답이 확인되었습니다."
    elif probe_write and u40_wr and not std_wr:
        result["card_type"] = "gen1"
        result["reason"] = "0x40 unlock 경로로 block0 write가 가능하고 direct write는 실패했습니다."
    elif probe_write and std_wr and not u40_wr:
        result["card_type"] = "gen2/cuid"
        result["reason"] = "표준 인증 + direct block0 write가 가능했습니다."
    elif probe_write and std_wr and u40_wr:
        result["card_type"] = "hybrid"
        result["reason"] = "unlock40/direct-write 두 경로 모두 동작합니다."
    elif not probe_write:
        if result["unlock40_read"]:
            result["card_type"] = "likely-gen1"
            result["reason"] = "0x40 unlock read가 가능해 Gen1 계열로 보입니다. (--probe-write 권장)"
        elif result["std_auth_block0"]:
            result["card_type"] = "likely-gen2-or-normal"
            result["reason"] = "표준 인증 read는 되지만 쓰기 프로브를 수행하지 않아 Gen2 확정 불가입니다."
        else:
            result["card_type"] = "unknown"
            result["reason"] = "추가 프로브가 필요합니다."
    else:
        result["card_type"] = "normal-or-locked"
        result["reason"] = "magic backdoor/direct-write가 확인되지 않았습니다."

    return result


def print_result(r):
    print("\n" + "=" * 64)
    print("  RFID 카드 타입 분류 결과")
    print("-" * 64)
    print(f"  UID:                  {r['uid_hex']}")
    print(f"  Gen1a backdoor:       {'YES' if r['gen1a_backdoor'] else 'NO'}")
    print(f"  Unlock40 read:        {'YES' if r['unlock40_read'] else 'NO'}")
    print(f"  Std auth+read block0: {'YES' if r['std_auth_block0'] else 'NO'}")

    def yn(value):
        if value is None:
            return "N/A"
        return "YES" if value else "NO"

    print(f"  Std direct write b0:  {yn(r['std_direct_write_block0'])}")
    print(f"  Unlock40 write b0:    {yn(r['unlock40_write_block0'])}")
    print("-" * 64)
    print(f"  분류: {r['card_type']}")
    print(f"  근거: {r['reason']}")
    print("=" * 64 + "\n")


def main():
    parser = argparse.ArgumentParser(description="MIFARE Classic magic card classifier")
    parser.add_argument(
        "--probe-write",
        action="store_true",
        help="block0 동일 데이터 재기록(write verify)까지 수행해 gen1/gen2를 적극 판별",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=None,
        help="카드 감지 타임아웃(초). 미지정 시 무한 대기",
    )
    args = parser.parse_args()

    print("카드를 리더기에 가까이 대주세요...")
    reader = init_reader()
    uid = connect(reader, timeout_sec=args.timeout)
    if uid is None:
        print("[오류] 카드를 감지하지 못했습니다.")
        return

    if args.probe_write:
        print("[주의] --probe-write: block0에 동일 데이터를 다시 쓰는 테스트를 수행합니다.")
        print("       카드를 움직이지 마세요.\n")
    else:
        print("[안내] read-only 모드입니다. gen2/cuid 확정에는 --probe-write 사용 권장.\n")

    result = classify(reader, uid, probe_write=args.probe_write)
    print_result(result)


if __name__ == "__main__":
    main()
