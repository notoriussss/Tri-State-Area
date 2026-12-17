"""Control de la Pololu Maestro por USB.

Basado en la clase Maestro de Stalin (codigo_python/maestro.py). Se agregan:
- trabajar en microsegundos (us), que es lo que se anota al calibrar;
- límites de seguridad por canal (nunca se manda un pulso fuera de rango);
- aceleración y espera real a que los servos terminen de moverse.

La Maestro trabaja internamente en cuartos de microsegundo: 1500 us = 6000.
"""
import sys
import time
import traceback
import serial


class Maestro:
    def __init__(self, port="/dev/ttyACM0", timeout=1, limits=None):
        self.ser = serial.Serial(port, timeout=timeout)
        # limits: {canal: (min_us, max_us)}
        self.limits = limits or {}
        self.last_targets = {}   # {canal: cuartos de us} del último objetivo enviado (diagnóstico de wait())

    def close(self):
        if self.ser.is_open:
            self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()

    # --- comandos crudos (cuartos de microsegundo) ---
    def get_position(self, channel):
        self.ser.write(bytes([0x90, channel]))
        r = self.ser.read(2)
        if len(r) != 2:
            raise IOError(f"Sin respuesta del canal {channel}. ¿Está conectada la Maestro?")
        return r[0] + 256 * r[1]

    def set_target(self, channel, target):
        self.last_targets[channel] = target
        self.ser.write(bytes([0x84, channel, target & 0x7F, (target >> 7) & 0x7F]))

    def set_speed(self, channel, speed):
        self.ser.write(bytes([0x87, channel, speed & 0x7F, (speed >> 7) & 0x7F]))

    def set_acceleration(self, channel, accel):
        self.ser.write(bytes([0x89, channel, accel & 0x7F, (accel >> 7) & 0x7F]))

    def is_moving(self):
        """True mientras algún servo no haya llegado a su objetivo."""
        self.ser.write(bytes([0x93]))
        r = self.ser.read(1)
        return bool(r and r[0])

    # --- en microsegundos, con límites ---
    def get_us(self, channel):
        return self.get_position(channel) / 4

    def _clamp_us(self, channel, us):
        """Clamps `us` to the channel limits, warning when it had to; shared by set_us/set_targets."""
        lo, hi = self.limits.get(channel, (500, 2500))
        if not lo <= us <= hi:
            clamped = min(max(us, lo), hi)
            print(f"  [aviso] canal {channel}: {us:.0f} us fuera de [{lo}, {hi}], se usa {clamped:.0f}")
            us = clamped
        return us

    def set_us(self, channel, us):
        self.set_target(channel, int(round(self._clamp_us(channel, us) * 4)))

    def set_targets(self, targets):
        """Sets several channels at once with Set Multiple Targets (0x9F).

        The command only takes consecutive channels, so the channels are split into runs of
        consecutive numbers (Perry's are 0, 2, 4...: one run each). Every frame goes out in a
        single write() so the Maestro receives them back to back, not one syscall apart.

        Args:
            targets: {channel: us}; limits are enforced exactly as in set_us.
        """
        channels = sorted(targets)
        frames = bytearray()
        run = []
        for channel in channels:
            if run and channel != run[-1] + 1:
                frames += self._multi_target_frame(run, targets)
                run = []
            run.append(channel)
        if run:
            frames += self._multi_target_frame(run, targets)
        if frames:
            self.ser.write(bytes(frames))

    def _multi_target_frame(self, run, targets):
        frame = [0x9F, len(run), run[0]]
        for channel in run:
            quarter_us = int(round(self._clamp_us(channel, targets[channel]) * 4))
            self.last_targets[channel] = quarter_us
            frame += [quarter_us & 0x7F, (quarter_us >> 7) & 0x7F]
        return bytes(frame)

    def run_trajectory(self, samples):
        """Streams (t_s, {channel: us}) samples from motion.plan_move, paced on a monotonic clock.

        Each sample is sent at start + t_s, so a slow write does not accumulate drift. It
        returns once the last sample is sent; the servos may still be arriving (call wait()).
        """
        t0 = time.monotonic()
        for t_s, targets in samples:
            delay_s = t0 + t_s - time.monotonic()
            if delay_s > 0:
                time.sleep(delay_s)
            self.set_targets(targets)

    def _report_timeout(self, timeout):
        """Diagnostic for a wait() that timed out: who called it and which channels are not at their target."""
        caller = " <- ".join(f"{f.name}:{f.lineno}" for f in traceback.extract_stack()[-4:-1][::-1])
        pending = {}
        for channel, target in self.last_targets.items():
            try:
                pos = self.get_position(channel)
            except IOError:
                continue
            if pos != target:
                pending[channel] = (pos / 4, target / 4)
        print(f"[maestro] wait(): {timeout:.0f} s sin llegar. {caller}. Canal: (actual, objetivo) us = {pending}",
              file=sys.stderr, flush=True)

    def wait(self, timeout=8.0):
        """Espera a que todos los servos lleguen. Devuelve False si se agotó el tiempo."""
        t0 = time.time()
        while self.is_moving():
            if time.time() - t0 > timeout:
                self._report_timeout(timeout)
                return False
            time.sleep(0.05)
        return True
