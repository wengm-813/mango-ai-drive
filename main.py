import board
import time
from machine import Pin, PWM, UART

MAX_FORWARD = 50
MAX_REVERSE = 30
TIMEOUT_MS = 500
REVERSE_DELAY_MS = 300
# Confirmed: M2 left, M1 right
left_motor = (PWM(Pin(board.M2A)), PWM(Pin(board.M2B)))
right_motor = (PWM(Pin(board.M1A)), PWM(Pin(board.M1B)))
for motor in left_motor + right_motor:
    motor.duty_u16(0)
    motor.freq(100)
uart = UART(board.BLE_UART, baudrate=115200,
            tx=Pin(board.BLE_TX), rx=Pin(board.BLE_RX))
target = (0, 0)
actual = (0, 0)
last_sign = 0
stopped_at = time.ticks_ms()
last_command = stopped_at

def motor_run(pair, speed):
    a, b = pair
    duty = abs(speed) * 65535 // 100
    if speed > 0:
        b.duty_u16(0)
        a.duty_u16(duty)
    elif speed < 0:
        a.duty_u16(0)
        b.duty_u16(duty)
    else:
        a.duty_u16(0)
        b.duty_u16(0)

def stop():
    global actual, stopped_at
    if actual != (0, 0):
        stopped_at = time.ticks_ms()
    for motor in left_motor + right_motor:
        motor.duty_u16(0)
    actual = (0, 0)

def cancel():
    global target
    target = (0, 0)
    stop()

def command(raw):
    global target, last_command
    try:
        text = raw.decode().strip().upper()
        if text == 'STOP':
            cancel()
        else:
            l, r = map(int, text.split(','))
            if not (-100 <= l <= 100 and -100 <= r <= 100) or l*r < 0:
                raise ValueError('Invalid motor command')
            target = tuple(max(-MAX_REVERSE, min(MAX_FORWARD, v)) for v in (l, r))
            if target == (0, 0):
                stop()
        last_command = time.ticks_ms()
    except Exception:
        cancel()

def update():
    global actual, last_sign
    if target == (0, 0):
        stop()
        return
    direction = 1 if sum(target) > 0 else -1
    if last_sign and direction != last_sign:
        stop()
        if time.ticks_diff(time.ticks_ms(), stopped_at) < REVERSE_DELAY_MS:
            return
    if actual != target:
        motor_run(left_motor, target[0])
        motor_run(right_motor, target[1])
        actual = target
        last_sign = direction
        print('LEFT:', actual[0], 'RIGHT:', actual[1])

buffer = bytearray()
discard = False
print('MANGO AI DRIVE V3.2 | M2 LEFT | M1 RIGHT | BLE 115200')
try:
    while True:
        if time.ticks_diff(time.ticks_ms(), last_command) > TIMEOUT_MS:
            if target != (0, 0) or actual != (0, 0):
                cancel()
                print('SAFETY STOP')
            if buffer:
                buffer = bytearray()
                discard = True
        if uart.any():
            for byte in uart.read(32) or b'':
                if byte == 10:
                    if not discard:
                        command(buffer)
                    buffer = bytearray()
                    discard = False
                elif not discard:
                    if len(buffer) < 32:
                        buffer.append(byte)
                    else:
                        cancel()
                        buffer = bytearray()
                        discard = True
        if time.ticks_diff(time.ticks_ms(), last_command) <= TIMEOUT_MS:
            update()
        else:
            cancel()
        time.sleep_ms(5)
finally:
    cancel()
