from firmware.pid import PIDController


def test_pid_proportional_output():
    pid = PIDController(kp=2.0, ki=0.0, kd=0.0)
    output = pid.calculate(10.0, 6.0, 0.1)
    assert output == 8.0
