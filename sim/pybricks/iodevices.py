import core


class PUPDevice:
    """SPIKE 허브에 꽂은 EV3 컬러센서(반사광 mode=0)만 재현. read() 1회마다
    시뮬 시간이 호출 비용(기본 1/(loop_hz×센서수))만큼 흘러 실기 루프 속도가 재현된다."""

    def __init__(self, port):
        self._port = port.name
        if self._port not in core.SIM.p["sensor_ports"]:
            raise ValueError("unknown sensor port: %s" % port)

    def read(self, mode=0):
        return (core.SIM.sensor_read(self._port),)

    def info(self):
        return {"id": 29}   # EV3 color sensor


# EV3(Pybricks v4)의 LUMPDevice = SPIKE의 PUPDevice와 같은 클래스 (센서 모드를 직접 골라 읽음)
LUMPDevice = PUPDevice


class AnalogSensor:
    """EV3 아날로그 입력. 시뮬에서는 프로파일 maker_line(Cytron Maker Line의 AN)만 재현한다."""

    def __init__(self, port, custom=False):
        self._port = port.name
        core.SIM.ml_check(self._port)

    def voltage(self):
        return core.SIM.ml_voltage()

    def active(self):
        pass

    def passive(self):
        pass
