#!/usr/bin/env python3
"""
RFID Clone Tool for RC522 + Raspberry Pi

기능:
  dump   - 카드 전체 데이터를 읽어 JSON 파일로 저장
  write  - 저장된 JSON 파일을 다른 카드에 쓰기
  compare - 현재 카드와 저장된 JSON 파일 비교
  list   - 저장된 덤프 파일 목록 보기

사용법:
  python3 rfid_clone.py dump  [파일명]
  python3 rfid_clone.py write <파일명>
  python3 rfid_clone.py compare <파일명> [--strict]
  python3 rfid_clone.py list

RC522 핀 연결:
  SDA  -> Pin 24 (GPIO8)
  SCK  -> Pin 23 (GPIO11)
  MOSI -> Pin 19 (GPIO10)
  MISO -> Pin 21 (GPIO9)
  RST  -> Pin 22 (GPIO25)
  3.3V -> Pin 1
  GND  -> Pin 6
"""

import json
import os
import signal
import spidev
import sys
import time
from datetime import datetime
from mfrc522 import MFRC522
import RPi.GPIO as GPIO

DEFAULT_KEY = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]
ZERO_KEY = [0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
COMMON_KEYS = [
    DEFAULT_KEY,
    ZERO_KEY,
]

SECTORS = 16
BLOCKS_PER_SECTOR = 4
TOTAL_BLOCKS = SECTORS * BLOCKS_PER_SECTOR

SPI_SPEED = 100000
RST_PIN = 25

DUMP_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "rfid_dumps")

# 쓰면 안 되는 블록: 각 섹터의 trailer (3,7,11,...,63)
# 블록 0은 Gen1a(Chinese Magic Card) 백도어 명령으로 쓸 수 있으므로 별도 처리
TRAILER_BLOCKS = {s * BLOCKS_PER_SECTOR + 3 for s in range(SECTORS)}
SKIP_BLOCKS = TRAILER_BLOCKS


def cleanup_and_exit(*_):
    print("\n종료합니다.")
    sys.exit(0)


signal.signal(signal.SIGINT, cleanup_and_exit)


# ── RC522 초기화 ──

def init_reader():
    """rfid_test.py와 동일한 방식으로 초기화한다."""
    GPIO.setwarnings(False)
    GPIO.setmode(GPIO.BCM)
    GPIO.setup(RST_PIN, GPIO.OUT)

    GPIO.output(RST_PIN, GPIO.LOW)
    time.sleep(0.05)
    GPIO.output(RST_PIN, GPIO.HIGH)
    time.sleep(0.05)

    spi = spidev.SpiDev()
    spi.open(0, 0)
    spi.max_speed_hz = SPI_SPEED

    def _read(addr):
        return spi.xfer2([((addr << 1) & 0x7E) | 0x80, 0])[1]

    def _write(addr, val):
        spi.xfer2([(addr << 1) & 0x7E, val])

    def _enable_antenna():
        tx = _read(0x14)
        _write(0x14, tx | 0x03)
        time.sleep(0.05)
        tx = _read(0x14)
        return tx, (tx & 0x03) == 0x03

    MAX_RETRIES = 3
    for attempt in range(1, MAX_RETRIES + 1):
        _write(0x01, 0x0F)
        time.sleep(0.1)

        tx, ok = _enable_antenna()
        if ok:
            print(f"[OK] 안테나 활성화 (TxControl=0x{tx:02X})")
            break
        else:
            print(f"[재시도 {attempt}/{MAX_RETRIES}] 안테나 활성화 실패 (TxControl=0x{tx:02X})")
            if attempt < MAX_RETRIES:
                # 하드 리셋 후 재시도
                GPIO.output(RST_PIN, GPIO.LOW)
                time.sleep(0.1)
                GPIO.output(RST_PIN, GPIO.HIGH)
                time.sleep(0.1)
            else:
                spi.close()
                print("[오류] 안테나 활성화 실패. 확인 사항:")
                print("  1) SPI 활성화 여부: ls /dev/spi*")
                print("  2) 배선 확인 (SDA/SCK/MOSI/MISO/RST)")
                print("  3) RC522 모듈 3.3V 전원 확인")
                sys.exit(1)

    _write(0x26, 0x07 << 4)
    spi.close()

    # MFRC522 객체 생성 후 라이브러리 init이 레지스터를 다시 바꿀 수 있으므로
    # 안테나/게인을 다시 강제로 올리고, 필요하면 한 번 더 재초기화한다.
    reader = MFRC522()
    reader.spi.max_speed_hz = SPI_SPEED

    def _repair_reader_antenna():
        reader.WriteReg(0x14, reader.ReadReg(0x14) | 0x03)
        reader.WriteReg(0x26, 0x07 << 4)
        time.sleep(0.05)
        tx = reader.ReadReg(0x14)
        return tx, (tx & 0x03) == 0x03

    tx, ok = _repair_reader_antenna()
    if not ok:
        reader = MFRC522()
        reader.spi.max_speed_hz = SPI_SPEED
        tx, ok = _repair_reader_antenna()

    if ok:
        print(f"[OK] 라이브러리 init 후 안테나 활성 (TxControl=0x{tx:02X})")
    else:
        print(f"[오류] 라이브러리 init 후 안테나 복구 실패 (TxControl=0x{tx:02X})")
        sys.exit(1)

    return reader


# ── 카드 연결 ──

def connect(reader, timeout_sec=None):
    """카드가 감지되면 UID를 반환한다. 일시적 안티콜리전 실패는 재시도한다."""
    print("카드를 리더기에 가까이 대주세요...")
    deadline = time.time() + timeout_sec if timeout_sec is not None else None
    anti_fail = 0

    while True:
        if deadline is not None and time.time() >= deadline:
            print("[오류] 카드 감지/안티콜리전 타임아웃")
            return None

        status, _ = reader.Request(reader.PICC_REQIDL)
        if status != reader.MI_OK:
            time.sleep(0.02)
            continue

        status, uid = reader.Anticoll()
        if status == reader.MI_OK and uid:
            reader.SelectTag(uid)
            return uid

        anti_fail += 1
        if anti_fail % 10 == 0:
            print(f"  [재시도] 안티콜리전 실패 {anti_fail}회")
        time.sleep(0.02)


def authenticate(reader, uid, block_num, key=None, auth_mode=None):
    trailer = (block_num // BLOCKS_PER_SECTOR) * BLOCKS_PER_SECTOR + 3
    key = key or DEFAULT_KEY
    auth_mode = auth_mode or reader.PICC_AUTHENT1A
    status = reader.Authenticate(
        auth_mode, trailer, key, uid
    )
    return status == reader.MI_OK


def iter_sector_auth_candidates(block_num, trailer_map=None):
    """
    섹터 trailer가 dump에 있으면 해당 Key A/Key B를 우선 시도하고,
    실패 시 널리 쓰이는 공통 키를 fallback으로 시도한다.
    """
    sector = block_num // BLOCKS_PER_SECTOR
    seen = set()
    candidates = []

    def add_candidate(auth_mode, key):
        norm_key = tuple(int(x) & 0xFF for x in key)
        token = (auth_mode, norm_key)
        if token in seen:
            return
        seen.add(token)
        candidates.append((auth_mode, list(norm_key)))

    trailer = trailer_map.get(sector) if trailer_map else None
    if trailer:
        key_a = trailer[:6]
        key_b = trailer[10:16]
        add_candidate("A", key_a)
        add_candidate("B", key_b)

    for key in COMMON_KEYS:
        add_candidate("A", key)
        add_candidate("B", key)

    return candidates


def authenticate_any(reader, uid, block_num, trailer_map=None):
    for auth_name, key in iter_sector_auth_candidates(block_num, trailer_map):
        auth_mode = reader.PICC_AUTHENT1A if auth_name == "A" else reader.PICC_AUTHENT1B
        if authenticate(reader, uid, block_num, key=key, auth_mode=auth_mode):
            return True, auth_name, key
        stop_auth(reader)
        time.sleep(0.01)

    return False, None, None


def stop_auth(reader):
    """라이브러리 버전에 따라 인증 세션을 종료한다."""
    if hasattr(reader, "StopCrypto1"):
        reader.StopCrypto1()
    elif hasattr(reader, "StopAuth"):
        reader.StopAuth()


def recover_and_reselect(reader, expected_uid=None, retries=3):
    """
    인증/리드 실패 후 카드 세션을 복구한다.
    StopAuth -> Request -> Anticoll -> SelectTag 순서로 재동기화.
    성공 시 감지된 UID를 반환하고, 실패 시 None을 반환한다.
    """
    stop_auth(reader)
    time.sleep(0.02)

    for _ in range(retries):
        status, _ = reader.Request(reader.PICC_REQIDL)
        if status != reader.MI_OK and hasattr(reader, "PICC_REQALL"):
            status, _ = reader.Request(reader.PICC_REQALL)
        if status != reader.MI_OK:
            time.sleep(0.02)
            continue

        status, uid = reader.Anticoll()
        if status != reader.MI_OK or not uid:
            time.sleep(0.02)
            continue

        # 다른 카드가 잡히는 상황을 피하기 위해 기존 UID와 비교
        if expected_uid is not None and uid != expected_uid:
            time.sleep(0.02)
            continue

        reader.SelectTag(uid)
        return uid

    return None


# ── Gen1a (Chinese Magic Card) 백도어 ──

def _rc522_transceive(reader, data, bits=None):
    """
    MFRC522 저수준 송수신. bits를 지정하면 짧은 프레임(예: 7비트) 전송.
    mfrc522-python의 내부 ToCard/MFRC522_ToCard를 래핑한다.
    """
    # BitFramingReg(0x0D)에 전송 비트 수 설정
    if bits is not None:
        reader.WriteReg(0x0D, bits & 0x07)
    else:
        reader.WriteReg(0x0D, 0x00)

    # PCD_TRANSCEIVE = 0x0C
    tocard = getattr(reader, "MFRC522_ToCard", None) or getattr(reader, "ToCard", None)
    (status, back_data, back_bits) = tocard(0x0C, data)

    # BitFramingReg 복원
    reader.WriteReg(0x0D, 0x00)
    return status, back_data, back_bits


def _append_crc(reader, data):
    crc = reader.CalulateCRC(data)
    return list(data) + crc


def _halt_card(reader):
    """PICC_HALT(0x50, 0x00) 전송."""
    reader.WriteReg(0x0D, 0x00)
    tocard = getattr(reader, "MFRC522_ToCard", None) or getattr(reader, "ToCard", None)
    tocard(0x0C, _append_crc(reader, [0x50, 0x00]))


def detect_gen1a(reader):
    """
    Gen1a(Chinese Magic Card) 감지.
    HALT → 백도어 WUPA(0x40, 7비트) → 0x43 순서로 전송.
    카드가 ACK(0x0A)를 응답하면 Gen1a.
    """
    _halt_card(reader)
    time.sleep(0.01)

    # 백도어 WUPA: 0x40을 7비트 프레임으로 전송
    status, back_data, _ = _rc522_transceive(reader, [0x40], bits=7)
    if status != reader.MI_OK:
        return False
    if not back_data or back_data[0] != 0x0A:
        return False

    # 백도어 확인: 0x43 전송 → ACK(0x0A) 응답 기대
    status, back_data, _ = _rc522_transceive(reader, [0x43])
    if status != reader.MI_OK:
        return False
    if not back_data or back_data[0] != 0x0A:
        return False

    return True


def _enter_gen1a_backdoor(reader):
    """HALT -> 0x40(7bit) -> 0x43 순서로 Gen1a 백도어에 진입한다."""
    _halt_card(reader)
    time.sleep(0.01)

    status, _, _ = _rc522_transceive(reader, [0x40], bits=7)
    if status != reader.MI_OK:
        return False

    status, _, _ = _rc522_transceive(reader, [0x43])
    if status != reader.MI_OK:
        return False

    return True


def _enter_unlock40(reader):
    """HALT -> 0x40(7bit) 순서로 Gen1/unlock40 세션에 진입한다."""
    _halt_card(reader)
    time.sleep(0.01)

    status, _, _ = _rc522_transceive(reader, [0x40], bits=7)
    return status == reader.MI_OK


def write_block_gen1a(reader, block_num, data):
    """
    Gen1a 백도어를 이용하여 임의 블록에 쓰기.
    인증 없이 직접 PICC_WRITE(0xA0) 명령을 보낸다.

    반환: True(성공) / False(실패)
    """
    if not _enter_gen1a_backdoor(reader):
        return False

    status, back_data, _ = _rc522_transceive(reader, _append_crc(reader, [0xA0, block_num]))
    if status != reader.MI_OK:
        return False
    if not back_data or back_data[0] != 0x0A:
        return False

    status, back_data, _ = _rc522_transceive(reader, _append_crc(reader, data))
    if status != reader.MI_OK:
        return False
    if not back_data or back_data[0] != 0x0A:
        return False

    return True


def write_block0_gen1a(reader, data):
    """Gen1a 백도어를 이용하여 블록 0에 쓴다."""
    return write_block_gen1a(reader, 0, data)


def write_block_gen1(reader, block_num, data):
    """
    Gen1(unlock40) raw write.
    """
    if not _enter_unlock40(reader):
        return False

    status, back_data, _ = _rc522_transceive(reader, _append_crc(reader, [0xA0, block_num]))
    if status != reader.MI_OK:
        return False
    if not back_data or back_data[0] != 0x0A:
        return False

    status, back_data, _ = _rc522_transceive(reader, _append_crc(reader, data))
    if status != reader.MI_OK:
        return False
    if not back_data or back_data[0] != 0x0A:
        return False

    return True


def read_block_gen1a(reader, block_num):
    """
    Gen1a 백도어를 이용하여 임의 블록을 읽는다.
    """
    if not _enter_gen1a_backdoor(reader):
        return None

    status, back_data, _ = _rc522_transceive(reader, _append_crc(reader, [0x30, block_num]))
    if status != reader.MI_OK or not back_data:
        return None

    return back_data[:16]


def read_block0_gen1a(reader):
    """Gen1a 백도어를 이용하여 블록 0 읽기 (검증용)."""
    return read_block_gen1a(reader, 0)


def read_block_gen1(reader, block_num):
    """
    Gen1(unlock40) raw read.
    """
    if not _enter_unlock40(reader):
        return None

    status, back_data, _ = _rc522_transceive(reader, _append_crc(reader, [0x30, block_num]))
    if status != reader.MI_OK or not back_data:
        return None

    return back_data[:16]


def write_block_gen1_retry(reader, block_num, data, attempts=3):
    for _ in range(attempts):
        if write_block_gen1(reader, block_num, data):
            verify = read_block_gen1(reader, block_num)
            if block_equal(verify, data):
                return True
        time.sleep(0.03)
    return False


# ── 포맷 ──

def format_hex(data):
    return " ".join(f"{b:02X}" for b in data)


def format_ascii(data):
    return "".join(chr(b) if 32 <= b < 127 else "." for b in data)


def normalize_block_data(data):
    """
    블록 데이터를 [0..255] 길이 16 리스트로 정규화한다.
    허용 형식:
      - int 리스트/튜플 (JSON dump 기본 형식)
      - "AA BB CC ..." 형태의 HEX 문자열
    """
    if isinstance(data, str):
        parts = data.replace(",", " ").split()
        data = [int(p, 16) for p in parts]
    elif isinstance(data, tuple):
        data = list(data)
    elif isinstance(data, list):
        data = [int(x) for x in data]
    else:
        raise ValueError("지원하지 않는 데이터 형식")

    if len(data) != 16:
        raise ValueError(f"데이터 길이 오류({len(data)}): 16바이트 필요")

    if any((b < 0 or b > 255) for b in data):
        raise ValueError("바이트 범위 오류(0~255)")

    return data


def block_equal(actual, expected):
    """
    ReadTag 반환 타입(list/tuple/기타 iterable)을 16바이트 리스트로 정규화해 비교한다.
    """
    if actual is None:
        return False
    try:
        norm_actual = [int(x) & 0xFF for x in actual]
    except TypeError:
        return False
    return norm_actual == expected


def resolve_dump_path(filename):
    filepath = os.path.join(DUMP_DIR, filename)
    if os.path.exists(filepath):
        return filepath
    if os.path.exists(filename):
        return filename
    return None


def load_dump_file(filename):
    filepath = resolve_dump_path(filename)
    if filepath is None:
        print(f"[오류] 파일을 찾을 수 없습니다: {filename}")
        print("       rfid_dumps/ 디렉토리를 확인하세요.")
        return None, None

    with open(filepath) as f:
        dump_obj = json.load(f)

    blocks = dump_obj.get("blocks")
    if not isinstance(blocks, dict):
        print(f"[오류] 잘못된 dump 형식입니다: {filepath}")
        return None, None

    return filepath, dump_obj


def compare_block_maps(blocks_a, blocks_b, ignore_blocks=None):
    ignore_blocks = ignore_blocks or set()
    diffs = []
    all_keys = sorted(set(blocks_a.keys()) | set(blocks_b.keys()), key=lambda x: int(x))

    for key in all_keys:
        block_num = int(key)
        if block_num in ignore_blocks:
            continue

        a = blocks_a.get(key)
        b = blocks_b.get(key)
        if a is None:
            diffs.append((block_num, "missing_in_actual", None, b))
            continue
        if b is None:
            diffs.append((block_num, "missing_in_expected", a, None))
            continue
        if a != b:
            diffs.append((block_num, "different", a, b))

    return diffs


def print_block_diff(diff):
    block_num, kind, actual, expected = diff
    if kind == "missing_in_actual":
        print(f"  블록 {block_num:>2}: 현재 카드에는 없음")
        print(f"    기대값: {format_hex(expected)}")
        return
    if kind == "missing_in_expected":
        print(f"  블록 {block_num:>2}: dump 파일에는 없음")
        print(f"    현재값: {format_hex(actual)}")
        return

    changed = [str(i) for i, (a, b) in enumerate(zip(actual, expected)) if a != b]
    changed_text = ", ".join(changed) if changed else "-"
    print(f"  블록 {block_num:>2}: 다름 (byte index: {changed_text})")
    print(f"    현재값: {format_hex(actual)}")
    print(f"    기대값: {format_hex(expected)}")


def read_card_blocks(reader, uid):
    card_data = {}
    auth_fail = []
    read_fail = []

    for block_num in range(TOTAL_BLOCKS):
        if not authenticate(reader, uid, block_num):
            auth_fail.append(block_num)
            continue

        data = reader.ReadTag(block_num)
        if data:
            card_data[str(block_num)] = normalize_block_data(data)
        else:
            read_fail.append(block_num)

    stop_auth(reader)
    return card_data, auth_fail, read_fail


# ── DUMP: 카드 → JSON 파일 ──

def cmd_dump(filename=None):
    os.makedirs(DUMP_DIR, exist_ok=True)

    reader = init_reader()
    uid = connect(reader)
    if uid is None:
        print("  [재초기화] 리더를 다시 초기화하고 한 번 더 시도합니다...")
        reader = init_reader()
        uid = connect(reader)
        if uid is None:
            return

    uid_hex = format_hex(uid)
    print(f"\n  UID: {uid_hex}")
    print(f"  카드 데이터를 읽는 중... (카드를 움직이지 마세요)\n")

    card_data = {}
    ok_count = 0

    print(f"{'Block':>5}  {'Hex Data':<47}  {'ASCII'}")
    print(f"{'-' * 62}")

    for block_num in range(TOTAL_BLOCKS):
        if not authenticate(reader, uid, block_num):
            print(f"{block_num:>5}  {'(auth failed)':<47}")
            continue

        data = reader.ReadTag(block_num)
        if data:
            card_data[str(block_num)] = data
            ok_count += 1
            label = ""
            if block_num == 0:
                label = " <- Manufacturer (Gen1a/CUID: writable)"
            elif block_num % BLOCKS_PER_SECTOR == 3:
                label = " <- Trailer (skip)"
            print(f"{block_num:>5}  {format_hex(data):<47}  {format_ascii(data)}{label}")
        else:
            print(f"{block_num:>5}  {'(read failed)':<47}")

    stop_auth(reader)

    if ok_count == 0:
        print("\n[오류] 읽은 블록이 없습니다.")
        return

    if not filename:
        uid_tag = uid_hex.replace(" ", "")
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename = f"{uid_tag}_{timestamp}.json"

    if not filename.endswith(".json"):
        filename += ".json"

    filepath = os.path.join(DUMP_DIR, filename)

    dump_obj = {
        "uid": uid,
        "uid_hex": uid_hex,
        "dumped_at": datetime.now().isoformat(),
        "blocks": card_data,
    }

    with open(filepath, "w") as f:
        json.dump(dump_obj, f, indent=2)

    print(f"\n{'=' * 62}")
    print(f"  저장 완료: {filepath}")
    print(f"  읽은 블록: {ok_count}/{TOTAL_BLOCKS}")
    print(f"{'=' * 62}")


# ── WRITE: JSON 파일 → 카드 ──

def cmd_write(filename):
    filepath, dump_obj = load_dump_file(filename)
    if dump_obj is None:
        return

    blocks = dump_obj["blocks"]
    source_uid = dump_obj.get("uid_hex", "unknown")

    writable = {}
    trailer_map = {}
    for k, v in blocks.items():
        bnum = int(k)
        if bnum in TRAILER_BLOCKS:
            try:
                trailer_map[bnum // BLOCKS_PER_SECTOR] = normalize_block_data(v)
            except ValueError as e:
                print(f"[오류] trailer 블록 {bnum}: {e}")
                return
        if bnum in SKIP_BLOCKS:
            continue
        try:
            writable[bnum] = normalize_block_data(v)
        except ValueError as e:
            print(f"[오류] 블록 {bnum}: {e}")
            return

    if not writable:
        print("[오류] 쓸 수 있는 데이터 블록이 없습니다.")
        return

    print(f"\n  원본 UID: {source_uid}")
    print(f"  쓸 블록 수: {len(writable)} (trailer 블록 제외)")
    print()

    print(f"{'Block':>5}  {'Hex Data':<47}  {'ASCII'}")
    print(f"{'-' * 62}")
    for bnum in sorted(writable):
        data = writable[bnum]
        print(f"{bnum:>5}  {format_hex(data):<47}  {format_ascii(data)}")

    print()
    confirm = input("이 데이터를 새 카드에 쓰시겠습니까? (y/N): ").strip().lower()
    if confirm != "y":
        print("취소되었습니다.")
        return

    reader = init_reader()
    print()
    uid = connect(reader)
    if uid is None:
        return

    target_uid = format_hex(uid)
    print(f"  대상 카드 UID: {target_uid}")

    def reselect_current_card(retries=6):
        nonlocal uid
        refreshed_uid = recover_and_reselect(reader, expected_uid=None, retries=retries)
        if refreshed_uid is None:
            return False
        uid = refreshed_uid
        return True

    def ensure_auth(block_num, retries=3):
        """
        인증 실패 시 카드 세션 재동기화 후 재시도한다.
        블록 0(UID 변경 가능) 이후에도 현재 UID를 다시 잡아 AUTH ERROR 연쇄를 줄인다.
        """
        nonlocal uid

        for attempt in range(1, retries + 1):
            ok, auth_name, key = authenticate_any(reader, uid, block_num, trailer_map=trailer_map)
            if ok:
                if attempt > 1:
                    print(f"  [재인증] 블록 {block_num:>2}: Key {auth_name} {format_hex(key)}")
                return True

            refreshed_uid = recover_and_reselect(reader, expected_uid=None, retries=4)
            if refreshed_uid is not None:
                uid = refreshed_uid
                continue

            time.sleep(0.03)

        return False

    def refresh_uid_after_block0():
        nonlocal uid
        # 블록 0(UID 포함) 쓰기 후에는 인증에 사용할 UID를 다시 잡아야 한다.
        # 기존 UID로 인증하면 이후 블록에서 인증 실패가 발생할 수 있다.
        refreshed_uid = recover_and_reselect(reader, expected_uid=None, retries=6)
        if refreshed_uid is None:
            print("  [경고] UID 재동기화 실패 → 기존 UID로 계속 시도")
            return False
        uid = refreshed_uid
        print(f"  [재동기화] 현재 카드 UID: {format_hex(uid)}")
        return True

    # 블록 0이 포함된 경우 카드 타입 감지
    has_block0 = 0 in writable
    card_type = None  # "gen1a", "gen1", "cuid", 또는 None
    if has_block0:
        print(f"  블록 0 포함 → Magic Card 감지 중...")
        # 1) Gen1a 백도어 감지 시도
        if detect_gen1a(reader):
            card_type = "gen1a"
            print(f"  [OK] Gen1a 카드 감지 → 백도어로 블록 0 쓰기")
        elif read_block_gen1(reader, 0) is not None:
            card_type = "gen1"
            print(f"  [OK] Gen1 카드 감지 → unlock40 raw write 사용")
        else:
            # 2) CUID: 일반 인증으로 블록 0 쓰기 가능한지 시도
            card_type = "cuid"
            print(f"  [OK] Gen1a 아님 → CUID로 시도 (일반 인증 Write)")
        # 감지 후 카드를 다시 정상 상태로 복원
        stop_auth(reader)
        time.sleep(0.05)
        if card_type != "gen1" and not reselect_current_card():
            print("  [경고] 카드 재선택 실패")

    print(f"  쓰는 중... (카드를 움직이지 마세요)\n")

    ok = 0
    fail = 0

    for bnum in sorted(writable):
        data = writable[bnum]

        # 블록 0: Magic Card 타입에 따라 처리
        if bnum == 0:
            if card_type == "gen1a":
                # Gen1a: 백도어 명령으로 쓰기
                success = write_block0_gen1a(reader, data)
                if success:
                    verify = read_block0_gen1a(reader)
                    if verify and verify[:len(data)] == data:
                        print(f"  블록  0: OK (Gen1a 백도어)")
                        ok += 1
                        refresh_uid_after_block0()
                    else:
                        print(f"  블록  0: 쓰기 후 검증 실패")
                        fail += 1
                else:
                    print(f"  블록  0: 백도어 쓰기 실패")
                    fail += 1
                # 블록 0 처리 후 카드를 다시 정상 상태로 복원
                stop_auth(reader)
                time.sleep(0.05)
                if not reselect_current_card(retries=8):
                    print("  [경고] 블록 0 후 카드 재선택 실패")

            elif card_type == "gen1":
                success = write_block_gen1_retry(reader, 0, data)
                if success:
                    print(f"  블록  0: OK (Gen1 unlock40)")
                    ok += 1
                    refresh_uid_after_block0()
                else:
                    print(f"  블록  0: 쓰기 실패 (Gen1 unlock40)")
                    fail += 1
                stop_auth(reader)
                time.sleep(0.05)
                if not reselect_current_card(retries=8):
                    print("  [경고] 블록 0 후 카드 재선택 실패")

            elif card_type == "cuid":
                # CUID: 일반 인증 후 표준 Write
                block0_ok = False
                if not ensure_auth(0):
                    print(f"  블록  0: 인증 실패 (일반 카드일 수 있음)")
                    fail += 1
                else:
                    reader.WriteTag(0, data)
                    if not ensure_auth(0):
                        print(f"  블록  0: 쓰기 후 재인증 실패")
                        fail += 1
                    else:
                        verify = reader.ReadTag(0)
                        if block_equal(verify, data):
                            print(f"  블록  0: OK (CUID)")
                            ok += 1
                            block0_ok = True
                            refresh_uid_after_block0()
                        else:
                            print(f"  블록  0: 쓰기 실패 (일반 카드일 수 있음)")
                            fail += 1
                # CUID 블록 0 실패 시 카드 상태가 깨질 수 있으므로 복원
                if not block0_ok:
                    stop_auth(reader)
                    time.sleep(0.05)
                    if not reselect_current_card(retries=8):
                        print("  [경고] 블록 0 실패 후 카드 재선택 실패")
            else:
                print(f"  블록  0: 건너뜀 (Magic Card 아님)")

            continue

        if card_type == "gen1a":
            success = write_block_gen1a(reader, bnum, data)
            verify = read_block_gen1a(reader, bnum) if success else None
            if block_equal(verify, data):
                print(f"  블록 {bnum:>2}: OK (Gen1a 백도어)")
                ok += 1
            else:
                print(f"  블록 {bnum:>2}: 쓰기 실패 (Gen1a 백도어)")
                fail += 1
            stop_auth(reader)
            time.sleep(0.02)
            reselect_current_card()
            continue

        if card_type == "gen1":
            success = write_block_gen1_retry(reader, bnum, data)
            if success:
                print(f"  블록 {bnum:>2}: OK (Gen1 unlock40)")
                ok += 1
            else:
                print(f"  블록 {bnum:>2}: 쓰기 실패 (Gen1 unlock40)")
                fail += 1
            stop_auth(reader)
            time.sleep(0.02)
            reselect_current_card()
            continue

        if not ensure_auth(bnum):
            print(f"  블록 {bnum:>2}: 인증 실패")
            fail += 1
            continue

        reader.WriteTag(bnum, data)

        # mfrc522-python 0.0.8의 WriteTag는 상태를 반환하지 않으므로 읽기 검증으로 판단
        stop_auth(reader)
        time.sleep(0.02)
        if not reselect_current_card():
            print(f"  블록 {bnum:>2}: 쓰기 후 카드 재선택 실패")
            fail += 1
            continue
        if not ensure_auth(bnum):
            print(f"  블록 {bnum:>2}: 쓰기 후 재인증 실패")
            fail += 1
            continue

        verify = reader.ReadTag(bnum)
        if block_equal(verify, data):
            print(f"  블록 {bnum:>2}: OK")
            ok += 1
        else:
            print(f"  블록 {bnum:>2}: 쓰기 실패")
            fail += 1

    stop_auth(reader)

    print(f"\n{'=' * 62}")
    print(f"  완료  성공: {ok}  실패: {fail}")
    print(f"{'=' * 62}")


def cmd_compare(filename, strict=False):
    filepath, dump_obj = load_dump_file(filename)
    if dump_obj is None:
        return 2

    expected_blocks = {}
    for k, v in dump_obj["blocks"].items():
        try:
            expected_blocks[str(int(k))] = normalize_block_data(v)
        except ValueError as e:
            print(f"[오류] dump 파일 블록 {k}: {e}")
            return 2

    expected_uid = dump_obj.get("uid", [])
    expected_uid_hex = dump_obj.get("uid_hex", format_hex(expected_uid) if expected_uid else "unknown")

    reader = init_reader()
    uid = connect(reader)
    if uid is None:
        return 2

    actual_uid_hex = format_hex(uid)
    actual_blocks, auth_fail, read_fail = read_card_blocks(reader, uid)

    print(f"\n  비교 파일: {filepath}")
    print(f"  현재 카드 UID: {actual_uid_hex}")
    print(f"  dump UID:      {expected_uid_hex}")
    print(f"  읽은 블록: {len(actual_blocks)}/{TOTAL_BLOCKS}\n")

    same = True

    if strict:
        if list(uid) == expected_uid:
            print("  UID: 동일")
        else:
            print("  UID: 다름")
            same = False
    else:
        print("  UID: 비교 안 함 (--strict 사용 시 비교)")

    ignore_blocks = set() if strict else ({0} | SKIP_BLOCKS)
    diffs = compare_block_maps(actual_blocks, expected_blocks, ignore_blocks=ignore_blocks)

    if auth_fail:
        print(f"  인증 실패 블록: {', '.join(str(b) for b in auth_fail)}")
        same = False
    if read_fail:
        print(f"  읽기 실패 블록: {', '.join(str(b) for b in read_fail)}")
        same = False

    if diffs:
        same = False
        mode_text = "전체 블록 비교" if strict else "클론 비교 (block 0/trailer 제외)"
        print(f"\n  블록 비교 결과: 다름 [{mode_text}]")
        for diff in diffs:
            print_block_diff(diff)
    else:
        mode_text = "전체 블록 동일" if strict else "block 0/trailer 제외 시 동일"
        print(f"\n  블록 비교 결과: {mode_text}")

    print(f"\n{'=' * 62}")
    print(f"  RESULT: {'SAME' if same else 'DIFFERENT'}")
    print(f"{'=' * 62}")
    return 0 if same else 1


# ── RESET: GPIO + SPI 리셋 ──

def cmd_reset():
    print("\n  RC522 + SPI 리셋 시작\n")

    # 1) GPIO cleanup
    print("  [1/4] GPIO cleanup...")
    try:
        GPIO.setwarnings(False)
        GPIO.setmode(GPIO.BCM)
        GPIO.cleanup()
        print("        OK")
    except Exception as e:
        print(f"        실패: {e}")

    # 2) RST 핀 하드 리셋
    print("  [2/4] RC522 RST 핀 리셋...")
    try:
        GPIO.setwarnings(False)
        GPIO.setmode(GPIO.BCM)
        GPIO.setup(RST_PIN, GPIO.OUT)
        GPIO.output(RST_PIN, GPIO.LOW)
        time.sleep(0.2)
        GPIO.output(RST_PIN, GPIO.HIGH)
        time.sleep(0.2)
        print("        OK")
    except Exception as e:
        print(f"        실패: {e}")

    # 3) SPI 디바이스 확인
    print("  [3/4] SPI 디바이스 확인...")
    try:
        devs = sorted(d for d in os.listdir("/dev") if d.startswith("spidev0."))
        if devs:
            print(f"        OK → {' '.join(f'/dev/{d}' for d in devs)}")
        else:
            print("        /dev/spidev0.* 없음 → raspi-config에서 SPI 활성화 필요")
    except Exception as e:
        print(f"        실패: {e}")

    # 4) 초기화 테스트
    print("\n  [4/4] 초기화 테스트...")
    try:
        reader = init_reader()
        tx = reader.ReadReg(0x14)
        if (tx & 0x03) == 0x03:
            print(f"  [OK] reset 후 안테나 정상 (TxControl=0x{tx:02X})")
            print("  [OK] RC522 정상 작동\n")
        else:
            print(f"  [경고] reset 후 안테나 비활성 (TxControl=0x{tx:02X})")
            print("  [오류] init_reader 이후 안테나 상태가 비정상입니다\n")
    except Exception as e:
        print(f"  [오류] 초기화 실패: {e}")
        print("  → 배선을 확인하거나 라즈베리파이를 재부팅하세요.\n")


# ── LIST: 저장된 덤프 파일 목록 ──

def cmd_list():
    if not os.path.isdir(DUMP_DIR):
        print("저장된 덤프 파일이 없습니다.")
        return

    files = sorted(f for f in os.listdir(DUMP_DIR) if f.endswith(".json"))
    if not files:
        print("저장된 덤프 파일이 없습니다.")
        return

    print(f"\n  저장 위치: {DUMP_DIR}\n")
    for i, name in enumerate(files, 1):
        filepath = os.path.join(DUMP_DIR, name)
        with open(filepath) as f:
            obj = json.load(f)
        uid = obj.get("uid_hex", "?")
        when = obj.get("dumped_at", "?")
        block_count = len(obj.get("blocks", {}))
        print(f"  {i}. {name}")
        print(f"     UID: {uid}  |  블록: {block_count}  |  날짜: {when}")
    print()


# ── MAIN ──

def usage():
    print("""
사용법:
  python3 rfid_clone.py dump  [파일명]   카드를 읽어 JSON으로 저장
  python3 rfid_clone.py write <파일명>   JSON 데이터를 카드에 쓰기
  python3 rfid_clone.py compare <파일명> [--strict]   현재 카드와 JSON 비교
  python3 rfid_clone.py list             저장된 덤프 목록 보기
  python3 rfid_clone.py reset            GPIO + SPI + RC522 리셋
""")


def main():
    if len(sys.argv) < 2:
        usage()
        sys.exit(1)

    command = sys.argv[1].lower()

    if command == "dump":
        filename = sys.argv[2] if len(sys.argv) > 2 else None
        cmd_dump(filename)
    elif command == "write":
        if len(sys.argv) < 3:
            print("[오류] write 명령에는 파일명이 필요합니다.")
            usage()
            sys.exit(1)
        cmd_write(sys.argv[2])
    elif command == "compare":
        if len(sys.argv) < 3:
            print("[오류] compare 명령에는 파일명이 필요합니다.")
            usage()
            sys.exit(1)
        strict = False
        if len(sys.argv) >= 4:
            if len(sys.argv) == 4 and sys.argv[3] == "--strict":
                strict = True
            else:
                print("[오류] compare 명령은 --strict 옵션만 지원합니다.")
                usage()
                sys.exit(1)
        sys.exit(cmd_compare(sys.argv[2], strict=strict))
    elif command == "list":
        cmd_list()
    elif command == "reset":
        cmd_reset()
    else:
        print(f"[오류] 알 수 없는 명령: {command}")
        usage()
        sys.exit(1)


if __name__ == "__main__":
    main()
