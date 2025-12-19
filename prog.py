import random

VARIANT_ID: int = 1
VARIANT_TITLE: str = "Линейный мобильный робот"
VARIANT_CONTEXT: str = (
    "Кратко опишите контекст: среда, целевая функциональность, ключевые ограничения." \
    "Белая белая комната с черной направленной линией. Робот двигаеться вдоль направленной линиии при умеренных помехах ИК- датчиков" \
    "Роботу нельзя сходить с линии"
)

SCENARIO_A_ID: str = "SCN-A"
SCENARIO_A_GOAL: str = "Калибровка ИК датчиков на основе обработанных данных"
SCENARIO_B_ID: str = "SCN-B"
SCENARIO_B_GOAL: str = "На основе показаний с ИК-датчиков происходит управление колесами робота"

# PID-регулятор 
class PIDController:
    def __init__(self, kp, ki, kd):
        self.kp = kp # чувствительность (пропорциональная)
        self.ki = ki # накопление ошибки (интегральная)
        self.kd = kd # реакция на изменения (дифференциальная)
        # ошибки
        self.prev_error = 0
        self.integral = 0

    def update(self, error, dt=0.1):
        self.integral += error * dt                                                     # Накпление ошибки
        derivative = (error - self.prev_error) / dt                                     # Скоросить измение ошибки
        output = self.kp * error + self.ki * self.integral + self.kd * derivative       # Управляющий сигнал
        self.prev_error = error
        return max(-1, min(1, output))                                                  # Ограничение корректирующего сигнала

# Имитация работы датчиков
class IRLineSensor:
    def __init__(self, n_sensors):
        if not isinstance(n_sensors, int):
            raise TypeError("sensors должно быть целым числом")
        if n_sensors <= 0:
            raise ValueError("sensors должно быть положительным числом")
        
        self.n = n_sensors
        self.white = [1.0] * n_sensors
        self.black = [0.0] * n_sensors

    def calibrate(self, white_levels, black_levels):
        print("\n калибровка")
        for i in range(self.n):
            noise_w = random.uniform(-0.05, 0)
            noise_b = random.uniform(0, 0.05)
            self.white[i] = min(1.0, max(0.0, white_levels[i] + noise_w))
            self.black[i] = min(1.0, max(0.0, black_levels[i] + noise_b))
            print(f"  Датчик {i+1}: белый={self.white[i]:.2f}, чёрный={self.black[i]:.2f}")

    def read_normalized(self, raw_values):
        result = []
        for i in range(self.n):
            w, b = self.white[i], self.black[i]
            value = (raw_values[i] - b) / (w - b + 1e-6)            # нормализация данных для того что бы можно было отличить, что белое, а что черное
            result.append(max(0.0, min(1.0, value)))
        return result


# В твоём файле variant_1_robot.py (или как он называется)

class MotorPair:
    def __init__(self):
        self.last_left = 0.0
        self.last_right = 0.0

    def drive(self, base_speed=0.0, diff=0.0):

        left_raw = base_speed - diff
        right_raw = base_speed + diff

        left = round(max(-1.0, min(1.0, left_raw)), 10)
        right = round(max(-1.0, min(1.0, right_raw)), 10)

        self.last_left = left
        self.last_right = right
        print(f" Моторы: L = {left:+.2f}, R = {right:+.2f}")

        return left, right


class TrackState:
    def update(self, normalized_values):
        avg = sum(normalized_values) / len(normalized_values)
        return 0.2 <= avg <= 0.8


# Основной класс робота 
class LineFollowerRobot:
    def __init__(self, n_sensors=5):
        self.sensor = IRLineSensor(n_sensors)
        self.pid = PIDController(0.8, 0.0, 0.2)
        self.motors = MotorPair()
        self.track = TrackState()

    def calibrate(self):
        white = [1.0] * self.sensor.n
        black = [0.0] * self.sensor.n
        self.sensor.calibrate(white, black)

    def follow_line(self, measurements, label):
        on_track_count = 0
        off_track_count = 0

        for step, obj in enumerate(measurements, 1):
            # шум
            noisy = [max(0, min(1, v + random.uniform(-0.05, 0.05))) for v in obj]
            norm = self.sensor.read_normalized(noisy)

            # вычисляем ошибку и управляющее воздействие
            position = sum((i - (self.sensor.n - 1)/2) * (1 - norm[i]) for i in range(self.sensor.n))
            error = position / ((self.sensor.n - 1)/2)
            pid_out = self.pid.update(error)

            on_track = self.track.update(norm)
            state = "на линии" if on_track else "убежал"
            if on_track:
                on_track_count += 1
            else:
                off_track_count += 1

            # Вывод данных
            print(f"\nШаг {step}: {state}")
            print(f"  Сенсоры: {[f'{v:.2f}' for v in norm]}")
            print(f"  Ошибка = {error:+.2f}, PID = {pid_out:+.2f}")
            self.motors.drive(0.5, pid_out)

        # Итог
        print("\nИТОГ СЦЕНАРИЯ:")
        print(f"  На линии: {on_track_count} шагов")
        print(f"  Сошёл:    {off_track_count} шагов")
        if off_track_count == 0:
            print("Робот держится на линии.\n")
        else:
            print("Робот несколько раз сходил с линии.\n")



robot = LineFollowerRobot(n_sensors=5)

# SCN-1A — калибровка3
robot.calibrate()

# SCN-1B — слдеовании линии 
measurements_normal = [
    [0.9, 0.6, 0.2, 0.6, 0.9],
    [0.85, 0.55, 0.25, 0.55, 0.85],
    [0.8, 0.5, 0.3, 0.5, 0.8],
    [0.9, 0.5, 0.25, 0.5, 0.9],
    [0.85, 0.55, 0.3, 0.55, 0.85],
    [0.8, 0.5, 0.25, 0.5, 0.8],
    [0.85, 0.55, 0.25, 0.55, 0.85],
    [0.9, 0.6, 0.2, 0.6, 0.9],
    [0.9, 0.55, 0.25, 0.55, 0.9],
    [0.85, 0.5, 0.3, 0.5, 0.85],
]

robot.follow_line(measurements_normal, "Робот идёт по линии")