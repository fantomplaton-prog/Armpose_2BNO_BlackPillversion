"""Цикл стимуляции: кадр протеза -> кодировщик -> стимулятор.

Одна функция для всех экспериментов: что именно подавать, решает кодировщик,
а цикл отвечает за порядок, скорость, безопасность и запись.

От кодировщика цикл ждёт (так устроен Modulation):
    encoder(values, t)     -> {"amplitude", "frequency", "pulse_width", "details"}
    encoder.initial()      -> {"amplitude", "frequency", "pulse_width"} в покое
    encoder.max_amplitude  -> наибольшая амплитуда, которую он может выдать

Использование в ноутбуке:
    from prothese_experiments.runtime.loop import run_stimulation
    run_stimulation(prosthesis, shared, encoder, IOM, session=session)   # остановка — ■

    # с коэффициентом положения руки (поток ArmCoef от sender.py с ноутбука):
    run_stimulation(prosthesis, shared, encoder, IOM, session=session, arm_coef_stream="ArmCoef")
"""

import math
import time

from IPython.display import clear_output

from prothese_experiments.recording.session import NullRun
from prothese_experiments.stimulation.limits import load_amplitude_limit

_LABELS = {"amplitude": "амплитуда", "frequency": "частота", "pulse_width": "длительность"}


class ArmCoefInput:
    """Коэффициент положения руки из LSL-потока sender.py (3 канала:
    коэффициент, зона нутации, зона прецессии; зоны 0 = положение неизвестно).

    На каждом шаге цикла забирается всё накопившееся и берётся последнее
    значение — очередь из устаревших значений не копится.
    Нет данных дольше timeout_s — коэффициент 1.0 (стимуляция как без
    трекера), пока поток не вернётся.
    Значение вне 0…max_coef или не число — ошибка в таблице или в sender.py,
    стимуляция останавливается (как и для любой команды амплитуды выше потолка).
    """

    def __init__(self, stream_name: str, timeout_s: float, max_coef: float, resolve_s: float = 10.0):
        from pylsl import StreamInlet, resolve_byprop

        found = resolve_byprop("name", stream_name, timeout=resolve_s)
        if not found:
            raise RuntimeError(
                f"LSL-поток '{stream_name}' не найден за {resolve_s:g} с: запущен ли sender.py на "
                f"ноутбуке и в одной ли сети компьютеры? Стимуляция не начата"
            )
        self.inlet = StreamInlet(found[0])
        self.timeout_s = timeout_s
        self.max_coef = max_coef
        self.value = 1.0
        self.zones = (0, 0)
        self.fresh = False
        self._t = -math.inf

    def update(self, now: float) -> float:
        chunk, _ = self.inlet.pull_chunk(timeout=0.0)
        if chunk:
            coef, nz, pz = chunk[-1][:3]
            if not math.isfinite(coef) or coef < 0 or coef > self.max_coef:
                raise ValueError(
                    f"Коэффициент положения руки {coef} вне 0…{self.max_coef}. Стимуляция остановлена"
                )
            self.value, self.zones, self._t = float(coef), (int(nz), int(pz)), now
        elif now - self._t > self.timeout_s:
            self.value, self.zones = 1.0, (0, 0)
        self.fresh = now - self._t <= self.timeout_s
        return self.value


def run_stimulation(
    prosthesis,
    shared,
    encoder,
    stimulator,
    *,
    session=None,
    stimulator_config: str = "iom",
    display_s: float = 0.1,
    no_data_s: float = 0.5,
    arm_coef_stream: str | None = None,
    arm_coef_timeout_s: float = 1.0,
    arm_coef_max: float = 2.0,
    amp_step: float = 0.1,
) -> None:
    """Стимуляция по кадрам протеза, пока не нажата ■ или не случилась ошибка.

    prosthesis — из load_prosthesis, shared — очередь кадров из start_hm10,
    encoder    — кодировщик эксперимента (например, из make_encoder),
    stimulator — объект прибора (IOMStimulator или MockIOMStimulator),
    session    — из start_session; каждый вызов пишется в свою папку run_NN.
                 None — без записи.

    Безопасность:
      - потолок амплитуды берётся из configs/stimulators/<stimulator_config>.toml;
        если кодировщик может выдать больше, стимуляция не начинается;
      - любая команда амплитуды выше потолка, отрицательная или не число —
        это ошибка в коде или настройках, и стимуляция останавливается,
        а не продолжается со срезанным значением;
      - нет кадров дольше no_data_s — амплитуда 0, пока они не вернутся;
      - при любом выходе из цикла (■, ошибка) — амплитуда 0 и выключение.
      - если не удаётся записать данные, это тоже ошибка: стимуляция без
        записи с испытуемым бессмысленна, поэтому она останавливается.

    Скорость: на каждом шаге берётся самый свежий кадр (все кадры при этом
    записываются); экран обновляется не чаще раза в display_s и в управление
    не вмешивается.

    Положение руки (arm_coef_stream, например "ArmCoef" — поток sender.py):
      амплитуда кодировщика умножается на коэффициент из потока и
      округляется до amp_step мА. None — без коэффициента, всё как раньше.
      - поток ищется до включения стимуляции; не найден — стимуляция не начата;
      - кодировщик x arm_coef_max должен укладываться в потолок прибора,
        иначе стимуляция не начинается;
      - нет данных дольше arm_coef_timeout_s — коэффициент 1.0;
      - коэффициент вне 0…arm_coef_max — ошибка, стимуляция останавливается.
    """
    amp_limit = load_amplitude_limit(stimulator_config)
    if encoder.max_amplitude > amp_limit:
        raise ValueError(
            f"Кодировщик может выдать до {encoder.max_amplitude} мА, а потолок прибора {amp_limit} мА "
            f"(configs/stimulators/{stimulator_config}.toml). Стимуляция не начата"
        )

    arm = None
    if arm_coef_stream is not None:
        if encoder.max_amplitude * arm_coef_max > amp_limit:
            raise ValueError(
                f"С коэффициентом положения руки до x{arm_coef_max:g} амплитуда может дойти до "
                f"{encoder.max_amplitude * arm_coef_max:g} мА, а потолок прибора {amp_limit} мА. "
                f"Уменьшите максимум кодировщика или arm_coef_max. Стимуляция не начата"
            )
        arm = ArmCoefInput(arm_coef_stream, arm_coef_timeout_s, arm_coef_max)

    def with_arm_coef(amplitude: float) -> float:
        """Амплитуда кодировщика x коэффициент руки, с шагом amp_step.
        Потолок проверен выше; min() лишь гасит округление вверх на полшага."""
        if arm is None:
            return amplitude
        stepped = round(round(amplitude * arm.value / amp_step) * amp_step, 6)  # без хвостов 0.30000000000000004
        return min(stepped, amp_limit)

    run = session.new_run(encoder) if session is not None else NullRun()

    def send(command: str, value, reason: str) -> None:
        """Любая команда прибору — только через эту функцию: она записывает время до и после вызова."""
        t_before = time.monotonic()
        if value is None:
            getattr(stimulator, command)()
        else:
            getattr(stimulator, command)(value)
        run.command(t_before, time.monotonic(), command, value, reason)

    def set_amplitude(a: float, reason: str) -> float:
        a = float(a)
        if not math.isfinite(a) or a < 0 or a > amp_limit:
            raise ValueError(f"Команда амплитуды {a} мА вне 0…{amp_limit} мА. Стимуляция остановлена")
        send("change_amplitude", a, reason)
        return a

    print(f"Потолок амплитуды: {amp_limit} мА. Остановка — ■.")
    sent = {"amplitude": 0.0, "frequency": None, "pulse_width": None}   # что сейчас стоит на приборе
    last_frame_t = time.monotonic()
    last_show = 0.0
    end, error = "stop", None

    try:
        # параметры покоя выставляются до включения, чтобы стимуляция сразу шла с ними
        start = encoder.initial()
        send("change_frequency", start["frequency"], "start")
        send("change_pw", start["pulse_width"], "start")
        sent["frequency"], sent["pulse_width"] = start["frequency"], start["pulse_width"]
        sent["amplitude"] = set_amplitude(start["amplitude"], "start")
        send("begin_stim_full", None, "start")

        while True:
            # все накопившиеся кадры записываются, для стимуляции берётся самый свежий
            latest = None
            while (item := shared.try_pop_timed()) is not None:
                t_frame, frame = item
                prosthesis.check_frame(frame)
                run.frame(t_frame, prosthesis.read(frame))
                latest = frame
            now = time.monotonic()
            if arm is not None:
                arm.update(now)

            if latest is None:
                if now - last_frame_t > no_data_s and sent["amplitude"] != 0.0:
                    sent["amplitude"] = set_amplitude(0.0, "no_data")
                time.sleep(0.002)
                continue
            last_frame_t = now

            target = encoder(prosthesis.read(latest), now)
            run.target(now, target)

            # прибору уходит только то, что изменилось
            amplitude = with_arm_coef(target["amplitude"])
            if amplitude != sent["amplitude"]:
                sent["amplitude"] = set_amplitude(amplitude, "encoder")
            if target["frequency"] != sent["frequency"]:
                send("change_frequency", target["frequency"], "encoder")
                sent["frequency"] = target["frequency"]
            if target["pulse_width"] != sent["pulse_width"]:
                send("change_pw", target["pulse_width"], "encoder")
                sent["pulse_width"] = target["pulse_width"]

            if now - last_show > display_s:
                last_show = now
                clear_output(wait=True)
                print(
                    f"амплитуда {sent['amplitude']:g} мА   частота {sent['frequency']:g} Гц   "
                    f"длительность {sent['pulse_width']:g} мкс"
                )
                for param, d in target.get("details", {}).items():
                    print(f"  {_LABELS.get(param, param):<12} <- {d['channel'] or '—':<16} признак {d['feature']:.2f}")
                if arm is not None:
                    if arm.fresh and arm.zones[0] > 0:
                        nz, pz = arm.zones
                        print(f"  положение руки: нутация {nz}, прецессия {pz}  ->  x{arm.value:.3f} "
                              f"(кодировщик {target['amplitude']:g} мА)")
                    else:
                        print(f"  положение руки: нет данных  ->  x{arm.value:.3f}")
    except KeyboardInterrupt:
        end = "stop"
    except Exception as exc:
        end, error = "error", f"{type(exc).__name__}: {exc}"
        raise
    finally:
        # выключение — в первую очередь; запись выключения — если получится
        try:
            send("change_amplitude", 0, "end")
            send("stop_stim_full", None, "end")
        finally:
            run.close(end, error)
            print("Стимуляция остановлена")