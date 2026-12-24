from firmware.pid import PIDController


def test_pid_proportional_output():
    pid = PIDController(kp=2.0, ki=0.0, kd=0.0)
    output = pid.calculate(10.0, 6.0, 0.1)
    assert output == 8.0
    
def test_pid_anti_windup_limits_output_and_prevents_integral_windup():
    pid = PIDController(kp=20.0, ki=5.0, kd=0.0)

    output = pid.calculate_with_limit(
        setpoint=10.0,
        measured_value=0.0,
        dt=1.0,
        output_limit=100.0,
    )

    assert output == 100.0
    assert pid.integral == 0.0
