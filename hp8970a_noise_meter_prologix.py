from __future__ import annotations

import sys
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Optional

try:
    import serial
    from serial import Serial
except ImportError:  # pragma: no cover
    serial = None
    Serial = None


# ----------------------------
# Configuration / defaults
# ----------------------------
HP8970A_ADDR = 8
PARAM_AVG = "F3"              # average factor, number of readings = 2^n
START_FREQ_MHZ = 10
STOP_FREQ_MHZ = 50
STEP_FREQ_MHZ = 1

# Prologix defaults
DEFAULT_COM_PORT = "COM17"
DEFAULT_BAUDRATE = 115200
SERIAL_TIMEOUT_S = 5.0
PROLOGIX_READ_TMO_MS = 3000    # Prologix manual range: 1..3000 ms

INSTRUMENT_ID = "HP8970A Noise Figure Meter S/N 2116A00215"
NOISE_SOURCE_ID = "RFD 2305 Noise Source"


@dataclass
class DataReturn:
    freq_mhz: int
    gain_db: float
    nf_db: float

    @property
    def str_freq_mhz(self) -> str:
        return str(self.freq_mhz)

    @property
    def str_gain_db(self) -> str:
        return f"{self.gain_db:.3f}"

    @property
    def str_nf_db(self) -> str:
        return f"{self.nf_db:.3f}"


class HP8970APrologix:
    def __init__(
        self,
        com_port: str = DEFAULT_COM_PORT,
        gpib_addr: int = HP8970A_ADDR,
        baudrate: int = DEFAULT_BAUDRATE,
        serial_timeout_s: float = SERIAL_TIMEOUT_S,
        prologix_read_tmo_ms: int = PROLOGIX_READ_TMO_MS,
        debug: bool = True,
    ) -> None:
        if serial is None:
            raise RuntimeError("pyserial is not installed. Install it with: pip install pyserial")

        self.com_port = com_port
        self.gpib_addr = gpib_addr
        self.baudrate = baudrate
        self.serial_timeout_s = serial_timeout_s
        self.prologix_read_tmo_ms = max(1, min(int(prologix_read_tmo_ms), 3000))
        self.debug = debug

        self.ser: Serial = serial.Serial(
            port=self.com_port,
            baudrate=self.baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=self.serial_timeout_s,
            write_timeout=self.serial_timeout_s,
        )

        self._flush_buffers()
        self._configure_prologix()

    def close(self) -> None:
        if getattr(self, "ser", None) is not None and self.ser.is_open:
            self.ser.close()

    def _flush_buffers(self) -> None:
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

    def _write_usb_line(self, line: str) -> None:
        if self.debug:
            print(f"USB TX: {line}")
        self.ser.write((line + "\n").encode("ascii", errors="replace"))
        self.ser.flush()

    def _read_usb_until_lf(self) -> str:
        raw = self.ser.read_until(b"\n")
        if not raw:
            raise TimeoutError("Timeout waiting for response from Prologix/instrument")
        text = raw.decode("ascii", errors="replace").strip()
        if self.debug:
            print(f"USB RX: {text}")
        return text

    def _prologix_cmd(self, cmd: str, sleep_s: float = 0.0) -> Optional[str]:
        self._write_usb_line(cmd)
        if sleep_s > 0:
            time.sleep(sleep_s)
        return None

    def _configure_prologix(self) -> None:
        # Keep the controller in a known state for this session.
        self._prologix_cmd("++mode 1", sleep_s=0.1)             # controller mode
        self._prologix_cmd("++auto 0", sleep_s=0.1)             # explicit reads only
        self._prologix_cmd(f"++addr {self.gpib_addr}", sleep_s=0.1)
        self._prologix_cmd("++eoi 1", sleep_s=0.1)              # assert EOI on writes
        self._prologix_cmd("++eos 3", sleep_s=0.1)              # no CR/LF appended to GPIB data
        self._prologix_cmd(f"++read_tmo_ms {self.prologix_read_tmo_ms}", sleep_s=0.1)
        self._prologix_cmd("++eot_enable 1", sleep_s=0.1)       # append a byte on EOI when reading back to USB
        self._prologix_cmd("++eot_char 10", sleep_s=0.1)        # LF
        self._prologix_cmd("++ifc", sleep_s=0.2)                # become controller-in-charge
        self._prologix_cmd("++clr", sleep_s=0.2)                # selected device clear
        self._flush_buffers()

    def write_instrument(self, cmd: str, sleep_s: float = 0.0) -> None:
        if self.debug:
            print(f"GPIB TX @{self.gpib_addr}: {cmd}")
        self._write_usb_line(cmd)
        if sleep_s > 0:
            time.sleep(sleep_s)

    def read_instrument(self) -> str:
        self._prologix_cmd("++read eoi")
        return self._read_usb_until_lf()

    def ask_after_write(self, cmd: str, sleep_s: float = 0.0) -> str:
        self.write_instrument(cmd, sleep_s=sleep_s)
        return self.read_instrument()

    @staticmethod
    def _parse_number(text: str) -> float:
        text = text.strip()
        if not text:
            raise ValueError("Empty numeric field in instrument response")
        return float(text)

    def set_freq_mhz(self, freq_mhz: int) -> None:
        self.write_instrument(f"FR{freq_mhz:d}MZ")

    def initialize(self, start_freq_mhz: int, avg_cmd: str = PARAM_AVG) -> None:
        print("Initializing 8970A")

        self.set_freq_mhz(start_freq_mhz)
        time.sleep(0.5)

        # Set measurement mode 1.0
        self.write_instrument("E0", sleep_s=0.5)

        # Set to calibrated noise & gain
        self.write_instrument("M2", sleep_s=0.5)

        # Set to noise figure in dB
        self.write_instrument("N0", sleep_s=0.5)

        # Set to maximum display resolution
        self.write_instrument("X0", sleep_s=0.5)

        # Set average factor
        self.write_instrument(avg_cmd, sleep_s=0.5)

        # Set output format to frequency, gain, NF
        self.write_instrument("H1", sleep_s=0.5)

        self.set_freq_mhz(start_freq_mhz)
        time.sleep(1.5)

        print("8970A init done")

    def get_data(self, retries: int = 3, settle_s: float = 0.0) -> DataReturn:
        last_error: Optional[Exception] = None

        for attempt in range(1, retries + 1):
            try:
                self._flush_buffers()
                if settle_s > 0:
                    time.sleep(settle_s)

                answer = self.ask_after_write("T2")
                parts = [p.strip() for p in answer.split(",")]
                if len(parts) < 3:
                    raise ValueError(f"Unexpected response: {answer!r}")

                freq_mhz = int(round(self._parse_number(parts[0])))
                gain_db = self._parse_number(parts[1])
                nf_db = self._parse_number(parts[2])
                return DataReturn(freq_mhz=freq_mhz, gain_db=gain_db, nf_db=nf_db)

            except Exception as exc:
                last_error = exc
                print(f"Read attempt {attempt}/{retries} failed: {exc}")
                time.sleep(0.5)

        raise RuntimeError(f"Unable to read valid data from instrument: {last_error}")


def write_general_header(file_obj, instrument_id: str, noise_source_id: str) -> None:
    now = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    file_obj.write(f"Date/Time:\t{now}\n")
    file_obj.write(f"Instrument:\t{instrument_id}\n")
    file_obj.write(f"Noise Source:\t{noise_source_id}\n")
    file_obj.write("\n")



def write_8970a_header(
    file_obj,
    start_freq_mhz: int,
    stop_freq_mhz: int,
    step_freq_mhz: int,
    comments: str,
) -> None:
    file_obj.write(f"Start Frequency (MHz):\t{start_freq_mhz}\n")
    file_obj.write(f"Stop Frequency (MHz):\t{stop_freq_mhz}\n")
    file_obj.write(f"Frequency Step (MHz):\t{step_freq_mhz}\n")
    file_obj.write("\n")
    file_obj.write(f"{comments}\n")
    file_obj.write("\n\n")
    file_obj.write("Freq\tGain\tNF\n")
    file_obj.write(" MHz\t  dB\tdB\n")
    file_obj.write("----\t----\t--\n")



def data_sweep(
    meter: HP8970APrologix,
    file_obj,
    start_freq_mhz: int,
    stop_freq_mhz: int,
    step_freq_mhz: int,
) -> None:
    # Clear out the last frequency entry, exactly like the Pascal program.
    freq = start_freq_mhz
    meter.set_freq_mhz(freq)
    time.sleep(2.5)
    _ = meter.get_data()

    while freq <= stop_freq_mhz:
        meter.set_freq_mhz(freq)
        time.sleep(3.0)
        data = meter.get_data()

        line = f"{data.str_freq_mhz}\t{data.str_gain_db}\t{data.str_nf_db}"
        file_obj.write(line + "\n")
        file_obj.flush()
        print(line.replace("\t", "    "))

        freq += step_freq_mhz



def prompt_with_default(prompt: str, default: str) -> str:
    value = input(f"{prompt} [{default}]: ").strip()
    return value or default



def main() -> int:
    com_port = prompt_with_default("Prologix COM port", DEFAULT_COM_PORT)
    gpib_addr = int(prompt_with_default("HP8970A GPIB address", str(HP8970A_ADDR)))
    baudrate = int(prompt_with_default("Serial baudrate", str(DEFAULT_BAUDRATE)))

    file_name = input("Enter file name: ").strip()
    if not file_name:
        print("No file name given.")
        return 1

    comments = input("Enter comments: ").strip()

    start_freq_mhz = int(prompt_with_default("Start frequency MHz", str(START_FREQ_MHZ)))
    stop_freq_mhz = int(prompt_with_default("Stop frequency MHz", str(STOP_FREQ_MHZ)))
    step_freq_mhz = int(prompt_with_default("Step frequency MHz", str(STEP_FREQ_MHZ)))
    param_avg = prompt_with_default("Average command", PARAM_AVG)

    output_path = Path(file_name).expanduser()
    output_path.parent.mkdir(parents=True, exist_ok=True)

    meter: Optional[HP8970APrologix] = None
    try:
        meter = HP8970APrologix(
            com_port=com_port,
            gpib_addr=gpib_addr,
            baudrate=baudrate,
        )
        with output_path.open("w", encoding="utf-8", newline="\n") as f:
            print(f"File created: {output_path}")
            write_general_header(f, INSTRUMENT_ID, NOISE_SOURCE_ID)
            meter.initialize(start_freq_mhz=start_freq_mhz, avg_cmd=param_avg)
            write_8970a_header(
                f,
                start_freq_mhz=start_freq_mhz,
                stop_freq_mhz=stop_freq_mhz,
                step_freq_mhz=step_freq_mhz,
                comments=comments,
            )
            f.write("\n")
            data_sweep(
                meter,
                f,
                start_freq_mhz=start_freq_mhz,
                stop_freq_mhz=stop_freq_mhz,
                step_freq_mhz=step_freq_mhz,
            )

        print("Done")
        return 0

    except KeyboardInterrupt:
        print("Aborted by user")
        return 130
    except Exception as exc:
        print(f"Error: {exc}")
        return 1
    finally:
        if meter is not None:
            meter.close()


if __name__ == "__main__":
    sys.exit(main())
