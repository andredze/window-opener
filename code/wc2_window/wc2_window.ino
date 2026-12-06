// WC2 · WeMos D1 mini / ESP8266 · веб-пульт открывателя.
// Прошей WeMos отдельно от макетки. После прошивки отключи USB.
// Подключись к Wi-Fi WC2-Window и открой http://192.168.4.1.
#include <Arduino.h>
#include <EEPROM.h>
#include <ESP8266WebServer.h>
#include <ESP8266WiFi.h>
#include <Ticker.h>

//==========================================================================================
// Настройки
//——————————————————————————————————————————————————————————————————————————————————————————

constexpr char WIFI_NAME[] = "WC2-Window";
constexpr char WIFI_PASSWORD[] = "WindowWC2-26";

// Стартовые ограничения. После замеров выставь время хода с небольшим запасом.
constexpr uint32_t SASH_MAX_MS = 12000;
constexpr uint32_t HANDLE_MAX_MS = 5000;
constexpr uint32_t JOG_MS = 160;
constexpr uint32_t MOTOR_PAUSE_MS = 350;
constexpr uint32_t LINK_TIMEOUT_MS = 2200;
constexpr uint32_t LOOP_TIMEOUT_MS = 180;
constexpr uint32_t HALL_SETTLE_MS = 24;
constexpr uint32_t HALL_SAMPLE_MS = 8;
constexpr uint32_t BOOT_SETTLE_MS = 220;
constexpr int A0_ACTIVE_MAX = 100;
constexpr int A0_FREE_MIN = 170;
constexpr int A0_FREE_MAX = 360;
constexpr int A0_MIN_GAP = 35;
constexpr uint32_t CALIBRATION_MAGIC = 0x57433231;
constexpr uint8_t ALL_CAPTURES = 0x0F;

enum End_t : uint8_t { SASH_OPEN, SASH_CLOSED, HANDLE_UNLOCKED, HANDLE_LOCKED, NO_END };
enum Hall_t : uint8_t { FREE, ACTIVE, UNCERTAIN };
enum Goal_t : uint8_t { NO_GOAL, OPEN_WINDOW, CLOSE_WINDOW, SINGLE_AXIS, JOG, MANUAL_RUN };
enum Message_t : uint8_t
{
    READY, OPERATING, DONE, STOPPED, SENSOR_ERROR, INTERLOCK, TIMEOUT,
    LINK_LOST, LOOP_STALLED, JOG_DONE
};

struct HallInput_t
{
    Hall_t raw = UNCERTAIN;
    Hall_t stable = UNCERTAIN;
    uint32_t changed = 0;
};

// Порядок физических входов: два Холла створки, два Холла ручки.
enum Input_t : uint8_t { HALL_D1, HALL_D2, HALL_D0, HALL_A0 };
enum CalibrationFlag_t : uint8_t
{
    SWAP_SASH_HALLS = 1, SWAP_HANDLE_HALLS = 2,
    REVERSE_SASH_MOTOR = 4, REVERSE_HANDLE_MOTOR = 8
};

struct Calibration_t
{
    uint32_t magic;
    uint16_t a0_active;
    uint16_t a0_free;
    uint8_t flags;
};

struct Capture_t
{
    uint16_t analog;
    uint8_t digital;
};

static const uint8_t MOTOR_OUTPUT[] = {D5, D6, D7, D8};
static Calibration_t calibration = {};
static Capture_t captures[4];
static uint8_t captured = 0;
static bool calibrating = false;

static ESP8266WebServer server(80);
static Ticker guard;
static HallInput_t halls[4];
static uint16_t a0 = 0;
static uint32_t boot_at = 0;
static uint32_t sampled_at = 0;
static uint32_t last_off = 0;
static bool armed = false;
static Goal_t goal = NO_GOAL;
static End_t target = NO_END;
static End_t next_target = NO_END;
static Message_t message = READY;
static uint32_t owner = 0;
static volatile uint32_t started_at = 0;
static volatile uint32_t drive_limit = 0;  // 0 отключает таймер движения.
static volatile Message_t time_stop = TIMEOUT;
static volatile uint32_t last_contact = 0;
static volatile uint32_t last_loop = 0;
static volatile bool driving = false;
static volatile Message_t guard_stop = READY;

//==========================================================================================
// Датчики и привод
//——————————————————————————————————————————————————————————————————————————————————————————

// Проверяет запись калибровки, прочитанную из flash или только что измеренную.
static bool ValidCalibration(const Calibration_t& value)
{
    return value.magic == CALIBRATION_MAGIC && !(value.flags & 0xF0) &&
           value.a0_free <= 1023 && int(value.a0_free) - int(value.a0_active) >= A0_MIN_GAP;
}

// Возвращает состояние A0 по двум измеренным уровням с зазором между ними.
static Hall_t AnalogState(int sample)
{
    if (!ValidCalibration(calibration))
    {
        if (sample <= A0_ACTIVE_MAX)
            return ACTIVE;
        return sample >= A0_FREE_MIN && sample <= A0_FREE_MAX ? FREE : UNCERTAIN;
    }

    const int gap = calibration.a0_free - calibration.a0_active;
    const int middle = calibration.a0_active + gap / 2;
    const int band = gap / 8;
    const int max_free = calibration.a0_free + max(45, gap / 2);
    if (sample <= middle - band)
        return ACTIVE;
    return sample >= middle + band && sample <= max_free ? FREE : UNCERTAIN;
}

// Сопоставляет физический вход с положением после калибровки.
static Hall_t EndState(End_t end)
{
    const uint8_t flag = end < HANDLE_UNLOCKED ? SWAP_SASH_HALLS : SWAP_HANDLE_HALLS;
    return halls[static_cast<uint8_t>(end) ^ bool(calibration.flags & flag)].stable;
}

// Преобразует выбранное направление с учётом полярности мотора.
static End_t ReverseIfNeeded(End_t end)
{
    const uint8_t flag = end < HANDLE_UNLOCKED ? REVERSE_SASH_MOTOR : REVERSE_HANDLE_MOTOR;
    return static_cast<End_t>(static_cast<uint8_t>(end) ^ bool(calibration.flags & flag));
}

// Показывает, что концевики пока нельзя использовать для остановки.
static bool ServiceMode()
{
    return calibrating || !ValidCalibration(calibration);
}

// Читает три цифровых Холла и A0. Принимает состояние после короткого фильтра дребезга.
static void SampleHalls(uint32_t now)
{
    if (now - sampled_at < HALL_SAMPLE_MS)
        return;

    sampled_at = now;
    a0 = analogRead(A0);
    const Hall_t sample[] = {
        digitalRead(D1) == LOW ? ACTIVE : FREE,
        digitalRead(D2) == LOW ? ACTIVE : FREE,
        digitalRead(D0) == LOW ? ACTIVE : FREE,
        AnalogState(a0)
    };

    for (unsigned i = 0; i < 4; ++i)
    {
        if (sample[i] != halls[i].raw)
        {
            halls[i].raw = sample[i];
            halls[i].changed = now;
        }
        else if (now - halls[i].changed >= HALL_SETTLE_MS)
            halls[i].stable = sample[i];
    }
}

// Возвращает true, пока каждый датчик читается и пары концевиков согласованы.
static bool HallsHealthy()
{
    for (const HallInput_t& hall : halls)
        if (hall.stable == UNCERTAIN)
            return false;

    return !(EndState(SASH_OPEN) == ACTIVE && EndState(SASH_CLOSED) == ACTIVE) &&
           !(EndState(HANDLE_UNLOCKED) == ACTIVE && EndState(HANDLE_LOCKED) == ACTIVE);
}

// Створку двигаем с отпертым замком, а ручку только у закрытой створки.
static bool InterlockAllows(End_t end)
{
    return end == SASH_OPEN || end == SASH_CLOSED
        ? EndState(HANDLE_UNLOCKED) == ACTIVE : EndState(SASH_CLOSED) == ACTIVE;
}

// Снимает питание со всех направлений драйвера.
static void OutputsOff()
{
    for (uint8_t pin : MOTOR_OUTPUT)
        digitalWrite(pin, LOW);
    driving = false;
}

// Останавливает операцию и запоминает причину для веб-пульта.
static void StopMotion(Message_t reason, uint32_t now)
{
    if (goal != NO_GOAL || driving)
        last_off = now;
    OutputsOff();
    goal = NO_GOAL;
    target = next_target = NO_END;
    owner = 0;
    message = reason;
    guard_stop = READY;
}

// Отключает мотор, если сетевой обработчик задержал основной цикл.
static void GuardTick()
{
    if (!driving)
        return;
    const uint32_t now = millis();
    if (now - last_contact >= LINK_TIMEOUT_MS)
        guard_stop = LINK_LOST;
    else if (drive_limit && now - started_at >= drive_limit)
        guard_stop = time_stop;
    else if (now - last_loop >= LOOP_TIMEOUT_MS)
        guard_stop = LOOP_STALLED;
    else
        return;
    OutputsOff();
}

// Выполняет один этап, останавливается на целевом Холле и выдерживает паузу между этапами.
static void MotionPoll(uint32_t now)
{
    last_loop = now;
    if (goal == NO_GOAL)
        return;

    if (guard_stop != READY || now - last_contact >= LINK_TIMEOUT_MS)
    {
        StopMotion(guard_stop != READY ? guard_stop : LINK_LOST, now);
        return;
    }
    const bool service = (goal == JOG || goal == MANUAL_RUN) && ServiceMode();
    if (!service && !HallsHealthy())
    {
        StopMotion(SENSOR_ERROR, now);
        return;
    }
    if (!service && !InterlockAllows(target))
    {
        StopMotion(INTERLOCK, now);
        return;
    }

    if (!service && EndState(target) == ACTIVE)
    {
        OutputsOff();
        last_off = now;
        if (next_target == NO_END)
            StopMotion(goal == JOG ? JOG_DONE : DONE, now);
        else
        {
            target = next_target;
            next_target = NO_END;
        }
        return;
    }

    if (driving)
    {
        if (drive_limit && now - started_at >= drive_limit)
            StopMotion(time_stop, now);
        return;
    }

    if (now - last_off >= MOTOR_PAUSE_MS)
    {
        if (goal == MANUAL_RUN)
            drive_limit = 0;
        else if (goal == JOG)
            drive_limit = JOG_MS;
        else
            drive_limit = target < HANDLE_UNLOCKED ? SASH_MAX_MS : HANDLE_MAX_MS;
        time_stop = goal == JOG ? JOG_DONE : TIMEOUT;
        started_at = now;
        digitalWrite(MOTOR_OUTPUT[service ? target : ReverseIfNeeded(target)], HIGH);
        driving = true;
    }
}

// Собирает последовательность из текущих показаний концевиков.
static bool PlanMotion(Goal_t requested, End_t end, uint32_t key, uint32_t now)
{
    End_t following = NO_END;
    if (requested == OPEN_WINDOW)
    {
        end = EndState(HANDLE_UNLOCKED) == ACTIVE ? SASH_OPEN : HANDLE_UNLOCKED;
        following = end == HANDLE_UNLOCKED ? SASH_OPEN : NO_END;
    }
    else if (requested == CLOSE_WINDOW)
    {
        end = EndState(SASH_CLOSED) == ACTIVE ? HANDLE_LOCKED : SASH_CLOSED;
        following = end == SASH_CLOSED ? HANDLE_LOCKED : NO_END;
    }
    const bool service = (requested == JOG || requested == MANUAL_RUN) && ServiceMode();
    if (end == NO_END || (!service && !InterlockAllows(end)))
        return false;

    goal = requested;
    target = end;
    next_target = following;
    owner = key;
    last_contact = now;
    message = OPERATING;
    MotionPoll(now);
    return true;
}

// Снимает показания неподвижного привода. Возвращает подсказку при нестабильном сигнале.
static const char* CapturePosition(End_t end, uint32_t now)
{
    if (!calibrating)
        return "Сначала нажми «Начать калибровку».";
    if (now - last_off < MOTOR_PAUSE_MS)
        return "Подожди, пока привод остановится.";

    Capture_t snapshot = {};
    const uint8_t first = end < HANDLE_UNLOCKED ? HALL_D1 : HALL_D0;
    const uint8_t last = end < HANDLE_UNLOCKED ? HALL_D2 : HALL_D0;
    for (uint8_t i = first; i <= last; ++i)
    {
        if (halls[i].raw != halls[i].stable || halls[i].stable == UNCERTAIN ||
            now - halls[i].changed < HALL_SETTLE_MS)
            return "Показания меняются. Останови механизм и повтори отметку.";
        if (halls[i].stable == ACTIVE)
            snapshot.digital |= 1U << i;
    }

    if (end < HANDLE_UNLOCKED)
    {
        if (snapshot.digital != 1 && snapshot.digital != 2)
            return "В крайнем положении створки должен сработать один из D1 и D2.";
    }
    else
    {
        int low = 1023;
        int high = 0;
        int sum = 0;
        for (unsigned i = 0; i < 5; ++i)
        {
            const int sample = analogRead(A0);
            low = min(low, sample);
            high = max(high, sample);
            sum += sample;
            delay(HALL_SAMPLE_MS);
        }
        if (high - low > A0_MIN_GAP / 2 ||
            (digitalRead(D0) == LOW) != (snapshot.digital != 0))
            return "D0 или A0 нестабильны. Повтори отметку ручки.";
        snapshot.analog = sum / 5;
    }
    captures[end] = snapshot;
    captured |= 1U << end;
    return nullptr;
}

// Вычисляет назначение датчиков, порог A0 и полярность моторов. Сохраняет одним действием.
static const char* SaveCalibration(bool sash_second, bool handle_second)
{
    if (!calibrating || captured != ALL_CAPTURES)
        return "Отметь все четыре крайних положения.";
    if (captures[SASH_OPEN].digital == captures[SASH_CLOSED].digital)
        return "В обоих положениях створки сработал один и тот же датчик.";
    const bool d0_unlocked = captures[HANDLE_UNLOCKED].digital != 0;
    const bool d0_locked = captures[HANDLE_LOCKED].digital != 0;
    if (d0_unlocked == d0_locked)
        return "D0 должен сработать только в одном из двух положений ручки.";

    Calibration_t value = {};
    value.magic = CALIBRATION_MAGIC;
    value.a0_active = captures[d0_unlocked ? HANDLE_LOCKED : HANDLE_UNLOCKED].analog;
    value.a0_free = captures[d0_unlocked ? HANDLE_UNLOCKED : HANDLE_LOCKED].analog;
    if (captures[SASH_OPEN].digital == 2) value.flags |= SWAP_SASH_HALLS;
    if (d0_locked) value.flags |= SWAP_HANDLE_HALLS;
    if (sash_second) value.flags |= REVERSE_SASH_MOTOR;
    if (handle_second) value.flags |= REVERSE_HANDLE_MOTOR;

    if (!ValidCalibration(value))
        return "A0 не различает положения ручки. Проверь магнит и вход A0, затем повтори отметки.";
    EEPROM.put(0, value);
    if (!EEPROM.commit())
        return "Не удалось записать калибровку во flash. Попробуй сохранить ещё раз.";

    calibration = value;
    halls[HALL_A0] = HallInput_t{};
    calibrating = false;
    captured = 0;
    armed = false;
    message = READY;
    return nullptr;
}

//==========================================================================================
// HTTP
//——————————————————————————————————————————————————————————————————————————————————————————

// Отличает запросы локальной страницы от обычных запросов сторонних сайтов.
static bool IsPanelRequest()
{
    if (server.header("X-WC2") == "panel")
        return true;
    server.send(403, "text/plain", "Forbidden");
    return false;
}

// Читает ключ вкладки, которая запустила движение.
static uint32_t ClientKey()
{
    const String value = server.arg("key");
    if (value.isEmpty() || value.length() > 8)
        return 0;
    char* end = nullptr;
    const unsigned long key = strtoul(value.c_str(), &end, 16);
    return end && *end == '\0' ? key : 0;
}

// Находит концевик для команды, управляющей одним приводом.
static End_t CommandEnd(const String& command)
{
    if (command == "sash-open") return SASH_OPEN;
    if (command == "sash-close") return SASH_CLOSED;
    if (command == "handle-unlock") return HANDLE_UNLOCKED;
    if (command == "handle-lock") return HANDLE_LOCKED;
    return NO_END;
}

// Возвращает состояния и продлевает работу только для вкладки, запустившей движение.
static void SendStatus()
{
    if (!IsPanelRequest())
        return;

    const uint32_t now = millis();
    SampleHalls(now);
    MotionPoll(now);
    if (owner && ClientKey() == owner)
        last_contact = now;

    char status[380];
    snprintf(status, sizeof(status),
             "{\"hall\":[%u,%u,%u,%u],\"raw\":[%u,%u,%u,%u],\"a0\":%u,"
             "\"armed\":%u,\"moving\":%u,\"manual\":%u,\"target\":%u,\"message\":%u,\"healthy\":%u,"
             "\"calibrated\":%u,\"calibrating\":%u,\"captured\":%u,\"flags\":%u,\"levels\":[%u,%u]}",
             unsigned(EndState(SASH_OPEN)), unsigned(EndState(SASH_CLOSED)),
             unsigned(EndState(HANDLE_UNLOCKED)), unsigned(EndState(HANDLE_LOCKED)),
             unsigned(halls[HALL_D1].stable), unsigned(halls[HALL_D2].stable),
             unsigned(halls[HALL_D0].stable), unsigned(halls[HALL_A0].stable),
             unsigned(a0), unsigned(armed), unsigned(goal != NO_GOAL),
             goal == JOG ? 1U : goal == MANUAL_RUN ? 2U : 0U,
             unsigned(target), unsigned(message), unsigned(HallsHealthy()),
             unsigned(ValidCalibration(calibration)), unsigned(calibrating), unsigned(captured),
             unsigned(calibration.flags), unsigned(calibration.a0_active), unsigned(calibration.a0_free));
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", status);
}

// Принимает команды пульта. Остановка доступна даже при ошибке датчиков.
static void ReceiveCommand()
{
    if (!IsPanelRequest())
        return;

    const String command = server.arg("do");
    const uint32_t now = millis();
    if (command == "stop" || command == "leave")
    {
        if (command == "stop" || (owner && owner == ClientKey()))
            StopMotion(STOPPED, now);
        server.send(204, "text/plain", "");
        return;
    }

    SampleHalls(now);
    MotionPoll(now);
    if (goal != NO_GOAL)
    {
        server.send(409, "text/plain; charset=utf-8", "Сначала останови текущее движение.");
        return;
    }
    if (command == "disarm")
    {
        armed = false;
        server.send(204, "text/plain", "");
        return;
    }
    if (command == "cal-start" || command == "cal-cancel")
    {
        armed = false;
        calibrating = command == "cal-start";
        captured = 0;
        message = READY;
        server.send(204, "text/plain", "");
        return;
    }
    if (command == "cal-save" || (command.startsWith("cap") && command.length() == 4 &&
                                  command[3] >= '0' && command[3] <= '3'))
    {
        const char* error = nullptr;
        if (command == "cal-save")
        {
            const String sash = server.arg("sash");
            const String handle = server.arg("handle");
            error = (sash == "0" || sash == "1") && (handle == "0" || handle == "1")
                ? SaveCalibration(sash == "1", handle == "1")
                : "Выбери направления открытия створки и отпирания ручки.";
        }
        else
            error = CapturePosition(static_cast<End_t>(command[3] - '0'), now);

        server.send(error ? 409 : 204, "text/plain; charset=utf-8", error ? error : "");
        return;
    }
    if (command == "arm")
    {
        if (ServiceMode() || !HallsHealthy() || now - boot_at < BOOT_SETTLE_MS)
        {
            server.send(409, "text/plain; charset=utf-8", "Заверши калибровку и проверь показания датчиков.");
            return;
        }
        armed = true;
        message = READY;
        server.send(204, "text/plain", "");
        return;
    }

    const uint32_t key = ClientKey();
    if (!key)
    {
        server.send(400, "text/plain; charset=utf-8", "Обнови страницу.");
        return;
    }

    Goal_t requested = SINGLE_AXIS;
    End_t end = CommandEnd(command);
    if (command == "open")
        requested = OPEN_WINDOW;
    else if (command == "close")
        requested = CLOSE_WINDOW;
    else if (command.length() == 4 && (command.startsWith("jog") || command.startsWith("run")) &&
             command[3] >= '0' && command[3] <= '3')
    {
        requested = command[0] == 'j' ? JOG : MANUAL_RUN;
        end = static_cast<End_t>(command[3] - '0');
        if (!ServiceMode())
            end = ReverseIfNeeded(end);
    }
    else if (end == NO_END)
    {
        server.send(400, "text/plain", "Unknown command");
        return;
    }

    const bool manual = requested == JOG || requested == MANUAL_RUN;
    if (manual == armed || (!manual && ServiceMode()))
    {
        server.send(409, "text/plain; charset=utf-8", manual
                    ? "Сначала выключи авторежим."
                    : "Сначала откалибруй положения и разреши авторежим.");
        return;
    }
    if (now - boot_at < BOOT_SETTLE_MS || (!ServiceMode() && !HallsHealthy()))
    {
        server.send(409, "text/plain; charset=utf-8", "Проверь показания датчиков Холла.");
        return;
    }
    if (PlanMotion(requested, end, key, now))
        server.send(204, "text/plain", "");
    else
        server.send(409, "text/plain; charset=utf-8",
                    "Для створки нужна отпертая ручка, для ручки — подтверждённая закрытая створка.");
}

//==========================================================================================
// Веб-пульт
//——————————————————————————————————————————————————————————————————————————————————————————

static const char PAGE[] PROGMEM = R"WC2PAGE(
<!doctype html>
<html lang="ru">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="theme-color" content="#183c33">
<title>Окно · WC2</title>
<style>
:root{color-scheme:light;--text:#183129;--muted:#4b6258;--green:#22614c;--line:#d5dfd6;font:16px system-ui,sans-serif}
*{box-sizing:border-box}
body{margin:0;background:#f3f5ec;color:var(--text);min-height:100vh}
main{width:min(100% - 32px,690px);margin:0 auto;padding:24px 0 42px}
header{display:flex;align-items:center;justify-content:space-between;gap:12px;margin:0 0 13px}
.brand{font-weight:760;letter-spacing:.08em}.connection{font-size:.86rem;color:var(--muted);display:flex;align-items:center;gap:7px}
.connection:before{content:"";height:8px;width:8px;border-radius:50%;background:#a27436}.connection[data-online="1"]:before{background:#31855a}
.hero{background:#183c33;color:#f8fbf2;border-radius:26px;padding:24px;min-height:205px;display:grid;grid-template-columns:1fr auto;align-items:center;gap:12px}
h1{font-size:clamp(1.7rem,6.6vw,2.7rem);line-height:1.04;letter-spacing:-.05em;margin:6px 0 10px}
.hero small,.hero p{color:#d8e6d9}.hero p{margin:0;font-size:.95rem}
.window{width:clamp(76px,24vw,150px);aspect-ratio:1/1;border:3px solid #d5ebd7;border-radius:11px;padding:7px;perspective:220px}
.pane{width:100%;height:100%;border:2px solid #a9d2b2;border-radius:4px;background:linear-gradient(145deg,#467d64,#2d5d4c);transform-origin:left center;transition:transform .35s ease,opacity .2s}
.pane:after{content:"";position:absolute;right:9px;top:43%;width:4px;height:20%;border-radius:8px;background:#d5ebd7}
.pane{position:relative}.window[data-state="open"] .pane{transform:rotateY(-38deg)}
.window[data-state="between"] .pane{transform:rotateY(-15deg)}
.window[data-state="unknown"] .pane{opacity:.42}
.progress{margin:0 8px;height:3px;overflow:hidden;border-radius:4px}
.progress[data-moving="1"]:after{content:"";display:block;width:40%;height:100%;background:#558f69;animation:travel 1.15s ease infinite alternate}
@keyframes travel{to{transform:translateX(150%)}}
.controls{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:9px}.controls{margin-top:12px}
button{font:inherit;font-weight:680;min-height:48px;padding:10px 8px;border-radius:12px;border:1px solid var(--line);background:#fff;color:var(--text);cursor:pointer}
button:focus-visible,summary:focus-visible{outline:2px solid #14644c;outline-offset:3px}
button:disabled{opacity:.49;cursor:default}
.primary{background:var(--green);border-color:var(--green);color:white}
.stop{grid-column:1/-1;color:#84251e;border-color:#deb5ae;background:#fff2ee}
.message{margin:12px 0;min-height:1.4em;font-size:.92rem;color:var(--muted)}
.drives{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(255px,100%),1fr));gap:9px;margin:12px 0}
.drive{padding:12px;border:1px solid var(--line);border-radius:14px;background:#fbfcf8}
.drive h2{margin:0;font-size:1.08rem}.drive p{font-size:.84rem;color:var(--muted);margin:4px 0 0}
.drive button{font-size:.89rem}
details{margin-top:9px;border:1px solid var(--line);border-radius:14px;background:#fbfcf8;padding:12px 14px}
summary{font-weight:720;cursor:pointer}details p{font-size:.9rem;line-height:1.5;color:var(--muted)}
.sensors{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px;margin:13px 0 0}
.sensors div{border-radius:8px;background:#edf2eb;padding:8px}.sensors dt{font-size:.79rem;color:var(--muted)}.sensors dd{margin:2px 0 0;font-weight:650;font-size:.9rem}
.config{width:100%;margin-top:10px}
.direction{display:grid;gap:4px;margin-top:8px;font-size:.84rem;color:var(--muted)}
select{width:100%;min-height:44px;background:white;color:var(--text);border:1px solid var(--line);border-radius:8px;padding:4px 8px;font:inherit}
.captures{margin-top:8px}.captures button{font-size:.87rem}.captures button[data-saved="1"]{border-color:#6b9b7e;background:#e7f2e7}
[hidden]{display:none!important}
@media(max-width:365px){main{width:calc(100% - 20px)}.hero{padding:16px;min-height:165px}}
@media(prefers-reduced-motion:reduce){*,*::after{animation:none!important;transition:none!important}}
</style>
</head>
<body>
<main>
<header><span class="brand">WC2</span><span class="connection" id="link" data-online="0">Подключение…</span></header>
<section class="hero" aria-label="Состояние окна">
 <div><small>Положение окна</small><h1 id="position">Ожидаю данные</h1><p id="handle">Ручка · —</p></div>
 <div class="window" id="window" data-state="unknown" aria-hidden="true"><div class="pane"></div></div>
</section>
<div class="progress" id="progress" aria-hidden="true"></div>
<div class="controls"><button class="stop" data-cmd="stop">Стоп</button></div>
<p class="message" id="message" role="status">Подключение к контроллеру…</p>
<details open>
 <summary>Ручное управление</summary>
 <p>«Пуск» без ограничения по времени. «Стоп» прерывает движение, импульс длится 160 мс. При калибровке останавливай привод вручную и подходи к упорам импульсами.</p>
 <div class="drives">
  <section class="drive" aria-labelledby="manual-sash-title">
   <h2 id="manual-sash-title">Створка</h2>
   <label class="direction">Направление
    <select id="dir0"><option value="0">1 · D5</option><option value="1">2 · D6</option></select>
   </label>
   <div class="controls">
    <button data-cmd="run" data-manual="0" disabled>Пуск</button>
    <button data-cmd="jog" data-manual="0" disabled>Импульс</button>
    <button class="stop" data-cmd="stop">Стоп</button>
   </div>
  </section>
  <section class="drive" aria-labelledby="manual-handle-title">
   <h2 id="manual-handle-title">Ручка</h2>
   <label class="direction">Направление
    <select id="dir1"><option value="0">1 · D7</option><option value="1">2 · D8</option></select>
   </label>
   <div class="controls">
    <button data-cmd="run" data-manual="1" disabled>Пуск</button>
    <button data-cmd="jog" data-manual="1" disabled>Импульс</button>
    <button class="stop" data-cmd="stop">Стоп</button>
   </div>
  </section>
 </div>
</details>
<details id="setup">
 <summary>Калибровка</summary>
 <p id="cal-status">Ожидаю данные…</p>
 <button class="config" data-cmd="cal-start" id="cal-start" disabled>Начать калибровку</button>
 <div id="cal-form" hidden>
  <p>Выставь каждое крайнее положение физически и нажми соответствующую кнопку. Ручку калибруй при закрытой створке. Между отметками можно двигать моторы из ручного блока.</p>
  <div class="controls captures">
   <button data-cmd="cap0" data-capture="0" disabled>Створка открыта</button>
   <button data-cmd="cap1" data-capture="1" disabled>Створка закрыта</button>
   <button data-cmd="cap2" data-capture="2" disabled>Ручка отперта</button>
   <button data-cmd="cap3" data-capture="3" disabled>Ручка заперта</button>
  </div>
  <label class="direction">Какое направление открывает створку?
   <select id="cal-sash"><option value="">Выбери после импульса</option><option value="0">1 · D5</option><option value="1">2 · D6</option></select>
  </label>
  <label class="direction">Какое направление отпирает ручку?
   <select id="cal-handle"><option value="">Выбери после импульса</option><option value="0">1 · D7</option><option value="1">2 · D8</option></select>
  </label>
  <div class="controls">
   <button class="primary" data-cmd="cal-save" disabled>Сохранить</button>
   <button data-cmd="cal-cancel" disabled>Отмена</button>
  </div>
 </div>
</details>
<details open>
 <summary>Датчики Холла</summary>
 <dl class="sensors">
  <div><dt id="label0">D1</dt><dd id="h0">—</dd></div>
  <div><dt id="label1">D2</dt><dd id="h1">—</dd></div>
  <div><dt id="label2">D0</dt><dd id="h2">—</dd></div>
  <div><dt id="label3">A0</dt><dd id="h3">—</dd></div>
 </dl>
</details>
<details>
 <summary>Авто до концевика</summary>
 <button class="config" id="arm" data-cmd="arm" disabled>Разрешить авторежим</button>
 <div class="controls">
  <button class="primary" data-cmd="open" disabled>Открыть окно</button>
  <button data-cmd="close" disabled>Закрыть и запереть</button>
 </div>
 <div class="drives">
  <section class="drive" aria-labelledby="sash-title">
   <h2 id="sash-title">Створка</h2>
   <p>Доступна, когда ручка отперта.</p>
   <div class="controls">
    <button data-cmd="sash-open" data-end="0" disabled>Открыть</button>
    <button data-cmd="sash-close" data-end="1" disabled>Закрыть</button>
   </div>
  </section>
  <section class="drive" aria-labelledby="handle-title">
   <h2 id="handle-title">Ручка</h2>
   <p>Доступна, когда створка закрыта.</p>
   <div class="controls">
    <button data-cmd="handle-unlock" data-end="2" disabled>Отпереть</button>
    <button data-cmd="handle-lock" data-end="3" disabled>Запереть</button>
   </div>
  </section>
 </div>
 <div class="controls"><button class="stop" data-cmd="stop">Стоп</button></div>
</details>
</main>
<script>
const $ = s => document.querySelector(s);
const buttons = [...document.querySelectorAll('[data-cmd]')];
const key = (crypto.getRandomValues(new Uint32Array(1))[0] || 1).toString(16);
const baseHeaders = {'X-WC2':'panel'};
const labels = ['Свободен','Сработал','Проверь уровень'];
const inputs = ['D1','D2','D0','A0'];
const ends = ['Створка открыта','Створка закрыта','Ручка отперта','Ручка заперта'];
const stages = ['Открываю створку','Закрываю створку','Отпираю ручку','Запираю ручку'];
const messages = ['Готово к управлению','Привод в работе','Положение достигнуто','Остановлено',
 'Проверь датчики Холла','Положение створки или ручки изменилось',
 'Остановлено по времени. Концевик не сработал','Остановлено: потеря связи',
 'Остановлено: задержка контроллера','Импульс завершён'];
let status = null;
let pending = false;
let stopQueued = false;
let generation = 0;
let error = '';
let calibrationOpen = false;

function render() {
 const s = status;
 const e = $('#link');
 e.dataset.online = s ? '1' : '0';
 e.textContent = s ? 'На связи' : 'Нет связи';
 const calibrated = s && s.calibrated && !s.calibrating;
 const h = calibrated && s.hall;
 const sash = h && h[0]===1 && h[1]===0 ? 'open'
  : h && h[0]===0 && h[1]===1 ? 'closed'
  : h && h[0]===0 && h[1]===0 ? 'between' : 'unknown';
 $('#window').dataset.state = sash;
 $('#position').textContent = {open:'Открыто',closed:'Закрыто',between:'Между упорами',
  unknown: s && !calibrated ? 'Нужна калибровка' : 'Положение неизвестно'}[sash];
 $('#handle').textContent = 'Ручка · ' + (h && h[2]===1 && h[3]===0 ? 'отперта'
  : h && h[2]===0 && h[3]===1 ? 'заперта' : h && h[2]===0 && h[3]===0 ? 'между упорами' : 'нет данных');
 $('#progress').dataset.moving = s && s.moving ? '1' : '0';
 const motion = s && s.manual
  ? (s.manual===1 ? 'Импульс' : 'Ручной пуск') + (s.target<2 ? ' створки' : ' ручки')
  : s && stages[s.target];
 $('#message').textContent = error || (!s ? 'Подключись к Wi-Fi WC2-Window.'
  : s.moving ? motion : s.message ? messages[s.message]
  : !calibrated ? 'Ручные команды доступны. Для авто откалибруй положения.'
  : !s.healthy ? 'Проверь датчики Холла.' : messages[0]);

 for (let i=0;i<4;i++) {
  const swap = calibrated ? (s.flags >> (i<2 ? 0 : 1)) & 1 : 0;
  $('#label'+i).textContent = inputs[i] + (calibrated ? ' · '+ends[i ^ swap] : '');
  $('#h'+i).textContent = s ? labels[s.raw[i]]+(i===3 ? ' · '+s.a0 : '') : '—';
 }

 const inCalibration = s ? !!s.calibrating : calibrationOpen;
 if (inCalibration && !calibrationOpen) {
  $('#cal-sash').value = s.calibrated ? String((s.flags >> 2) & 1) : '';
  $('#cal-handle').value = s.calibrated ? String((s.flags >> 3) & 1) : '';
 }
 calibrationOpen = inCalibration;
 $('#cal-form').hidden = !inCalibration;
 $('#cal-start').hidden = inCalibration;
 $('#cal-status').textContent = inCalibration ? 'Отметь положения и сохрани.'
  : calibrated ? 'Сохранено. A0: активен '+s.levels[0]+', свободен '+s.levels[1]+'.'
  : 'Калибровка ещё не сохранена.';
 $('#arm').dataset.cmd = s && s.armed ? 'disarm' : 'arm';
 $('#arm').textContent = s && s.armed ? 'Выключить авторежим' : 'Разрешить авторежим';
 for (const b of buttons) {
  const cmd = b.dataset.cmd;
  if (cmd==='stop') { b.disabled = false; continue; }

  const capture = b.dataset.capture;
  if (capture!==undefined) {
   const saved = !!(s && (s.captured & (1 << capture)));
   b.dataset.saved = saved ? '1' : '0';
   b.textContent = (saved ? '✓ ' : '') + ends[capture];
  }

  let blocked = !s || pending || !!s.moving;
  if (!blocked) {
   if (cmd==='cal-save') blocked = s.captured!==15 || $('#cal-sash').value==='' || $('#cal-handle').value==='';
   else if (cmd==='arm') blocked = !calibrated || !s.healthy;
   else if (b.dataset.manual!==undefined) {
    const axis = Number(b.dataset.manual);
    const rawEnd = axis*2+Number($('#dir'+axis).value);
    const target = rawEnd ^ ((s.flags >> (axis+2)) & 1);
    blocked = !!s.armed || (calibrated && (!s.healthy ||
     (target<2 ? h[2]!==1 : h[1]!==1) || h[target]===1));
   } else if (cmd==='open' || cmd==='close' || b.dataset.end!==undefined) {
    blocked = !s.armed || !calibrated || !s.healthy;
    if (!blocked && b.dataset.end!==undefined) {
     const target = Number(b.dataset.end);
     blocked = (target<2 ? h[2]!==1 : h[1]!==1) || h[target]===1;
    }
   }
  }
  b.disabled = !!blocked;
 }
}

async function request(path, options={}) {
 const controller = new AbortController();
 const timeout = setTimeout(()=>controller.abort(), 950);
 try {
  return await fetch(path, {cache:'no-store', ...options, headers:baseHeaders, signal:controller.signal});
 } finally {
  clearTimeout(timeout);
 }
}

async function readStatus() {
 const response = await request('/api/status'+(document.hidden ? '' : '?key='+key));
 if (!response.ok) throw Error();
 return response.json();
}

async function poll() {
 const ticket = generation;
 try {
  const sample = await readStatus();
  if (ticket===generation && !pending) { status = sample; render(); }
 } catch {
  if (ticket===generation && !pending) { status = null; render(); }
 } finally {
  setTimeout(poll, 340);
 }
}

function send(cmd, keepalive=false) {
 const params = new URLSearchParams({do:cmd,key});
 if (cmd==='cal-save') {
  params.set('sash',$('#cal-sash').value);
  params.set('handle',$('#cal-handle').value);
 }
 const url = '/api/cmd?'+params;
 return keepalive
  ? fetch(url,{method:'POST',headers:baseHeaders,keepalive:true})
  : request(url,{method:'POST'});
}

async function command(cmd) {
 if (pending) {
  if (cmd==='stop') {
   stopQueued = true;
   send('stop').catch(()=>{});
  }
  return;
 }
 pending = true;
 generation++;
 error = '';
 render();
 try {
  const response = await send(cmd);
  if (!response.ok) error = await response.text();
  else if (!stopQueued) status = await readStatus();
 } catch {
  error = 'Команда не подтверждена. Проверь связь и состояние окна.';
 } finally {
  pending = false;
  generation++;
  if (stopQueued) {
   stopQueued = false;
   void command('stop');
  } else render();
 }
}

for (const b of buttons) b.addEventListener('click',()=>{
 const axis = b.dataset.manual;
 const cmd = axis===undefined ? b.dataset.cmd : b.dataset.cmd+(Number(axis)*2+Number($('#dir'+axis).value));
 void command(cmd);
});
for (const id of ['#dir0','#dir1','#cal-sash','#cal-handle']) $(id).addEventListener('change',render);
document.addEventListener('visibilitychange',()=>{
 if (document.hidden) {
  if (pending) stopQueued = true;
  send('leave',true).catch(()=>{});
 }
});
window.addEventListener('pagehide',()=>send('leave',true).catch(()=>{}));
render();
poll();
</script>
</body>
</html>
)WC2PAGE";

//==========================================================================================

// Поднимает собственную Wi-Fi сеть. При включении все четыре входа драйвера выключены.
void setup()
{
    for (uint8_t pin : MOTOR_OUTPUT)
    {
        digitalWrite(pin, LOW);
        pinMode(pin, OUTPUT);
    }
    OutputsOff();
    pinMode(D1, INPUT);
    pinMode(D2, INPUT);
    pinMode(D0, INPUT);

    EEPROM.begin(sizeof(Calibration_t));
    EEPROM.get(0, calibration);
    if (!ValidCalibration(calibration))
        calibration = Calibration_t{};

    boot_at = millis();
    last_loop = last_off = boot_at;
    guard.attach_ms(20, GuardTick);

    WiFi.persistent(false);
    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(WIFI_NAME, WIFI_PASSWORD))
        return;

    server.collectHeaders("X-WC2");
    server.on("/", HTTP_GET, []() {
        server.sendHeader("Cache-Control", "no-store");
        server.send_P(200, PSTR("text/html; charset=utf-8"), PAGE);
    });
    server.on("/api/status", HTTP_GET, SendStatus);
    server.on("/api/cmd", HTTP_POST, ReceiveCommand);
    server.begin();
}

// Продолжает движение независимо от обновления страницы.
void loop()
{
    const uint32_t now = millis();
    SampleHalls(now);
    MotionPoll(now);
    server.handleClient();
    delay(1);
}
