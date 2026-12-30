//! YaJarvis plugin: BanlanX SP602E / SP621E BLE LED controllers.
//! Connects on demand through BlueZ D-Bus, keeps the BLE session for 2 minutes after the last
//! command, and supports per-channel control (1–4) for SP602E/CP602E.

use std::{
    collections::{BTreeMap, HashMap},
    sync::{Arc, LazyLock, Mutex, RwLock},
    time::Duration,
};

use jarvis_plugin_sdk::{
    json,
    process::{self, Init},
    Map, Plugin, Response, Value,
};
use tokio::time::{sleep, timeout, Instant};
use zbus::{Connection, DynamicType, OwnedObjectPath, OwnedVariant, Variant};

const BLUEZ: &str = "org.bluez";
const ADAPTER: &str = "org.bluez.Adapter1";
const DEVICE: &str = "org.bluez.Device1";
const GATT_CHRC: &str = "org.bluez.GattCharacteristic1";
const QUICK: Duration = Duration::from_millis(1600);
const CMD_WAIT: Duration = Duration::from_millis(1400);
const TOOL_WAIT: Duration = Duration::from_millis(14_000);
const ACTION_WAIT: Duration = Duration::from_millis(18_500);

type Props = HashMap<String, OwnedVariant>;
type Objects = HashMap<OwnedObjectPath, HashMap<String, Props>>;

static OPS: LazyLock<tokio::sync::Mutex<()>> = LazyLock::new(|| tokio::sync::Mutex::new(()));
static BRIGHT: LazyLock<Mutex<HashMap<String, u8>>> = LazyLock::new(|| Mutex::new(HashMap::new()));
static LAST_USED: LazyLock<Mutex<HashMap<String, Instant>>> = LazyLock::new(|| Mutex::new(HashMap::new()));

/// Сколько секунд держать BLE-соединение с контроллерами после последней команды.
/// 30 минут: повторные команды идут без переподключения, а 602-й не тратит время на новый
/// Connect (его повторное подключение после разрыва бывает медленным).
const SESSION_IDLE: Duration = Duration::from_secs(1800);

fn touch_session(mac: &str) {
    if let Ok(mut sessions) = LAST_USED.lock() {
        sessions.insert(mac.to_ascii_uppercase(), Instant::now());
    }
}

fn schedule_disconnect(mac: String) {
    let key = mac.to_ascii_uppercase();
    tokio::spawn(async move {
        sleep(SESSION_IDLE + Duration::from_millis(200)).await;
        let _guard = OPS.lock().await;
        let due = LAST_USED
            .lock()
            .ok()
            .and_then(|sessions| sessions.get(&key).copied())
            .is_some_and(|last| last.elapsed() >= SESSION_IDLE);
        if !due {
            return;
        }
        if let Ok(bus) = Bus::open().await
            && let Ok(objs) = bus.objects().await
            && let Some((path, props)) = find_device(&objs, &key)
            && flag(&props, "Connected")
        {
            match bus.call(&path, DEVICE, "Disconnect", &(), Duration::from_secs(3)).await {
                Ok(_) => eprintln!(
                    "banlanx-light: {key}: связь закрыта после {} с без команд",
                    SESSION_IDLE.as_secs()
                ),
                Err(e) => eprintln!("banlanx-light: {key}: не удалось закрыть связь: {e}"),
            }
        }
        if let Ok(mut sessions) = LAST_USED.lock() {
            sessions.remove(&key);
        }
    });
}

fn is_connection_lost(error: &str) -> bool {
    let e = error.to_ascii_lowercase();
    e.contains("notconnected")
        || e.contains("not connected")
        || e.contains("notready")
        || e.contains("unknownobject")
        || e.contains("unknown object")
        || e.contains("ffe1")
        || e.contains("timeout")
        || e.contains("неожиданно отключился")
        || e.contains("не готов")
        || e.contains("не ответил вовремя")
        || e.contains("сервис управления ffe1")
        || e.contains("inprogress")
        || e.contains("already")
        || e.contains("busy")
        || e.contains("уже идёт")
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Model {
    Sp621e,
    Sp602e,
}

#[derive(Clone, Debug)]
struct Light {
    name: String,
    key: String,
    stem: String,
    model: Model,
    mac: String,
    /// Пользовательские названия каналов 1–4 для SP602E/CP602E (пустая строка — канал без названия).
    channel_names: [String; 4],
}

impl Light {
    /// Маска каналов для команд контроллеру.
    /// У SP602E/CP602E: если названия каналов заданы — только эти каналы (битовая маска),
    /// если не задано ни одного — все каналы 0xFF. У SP621E маска не используется.
    fn active_mask(&self) -> u8 {
        if self.model != Model::Sp602e {
            return 0xFF;
        }
        let mut mask = 0u8;
        for (i, name) in self.channel_names.iter().enumerate() {
            if !name.is_empty() {
                mask |= 1 << i;
            }
        }
        if mask == 0 { 0xFF } else { mask }
    }

    fn channel_name(&self, channel: usize) -> &str {
        channel
            .checked_sub(1)
            .and_then(|i| self.channel_names.get(i))
            .map(String::as_str)
            .unwrap_or("")
    }
}

#[derive(Clone, Debug)]
struct ScannedLight {
    mac: String,
    label: String,
    model: Model,
}

struct AddedLight {
    name: Option<String>,
    mac: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Action {
    On,
    Off,
    Brightness(u8),
    Step(i8),
    Color(u8, u8, u8),
    /// Состояние из пресета: включение/выключение, цвет и/или яркость.
    State {
        on: bool,
        color: Option<(u8, u8, u8)>,
        brightness: Option<u8>,
    },
}

/// Пресет не привязан к контроллеру: хранит только название и желаемое состояние.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Preset {
    name: String,
    key: String,
    on: bool,
    color: Option<(u8, u8, u8)>,
    brightness: Option<u8>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PresetKind {
    Both,
    Color,
    Brightness,
    Off,
}

#[derive(Clone, Debug)]
struct PresetDraft {
    name: String,
    kind: PresetKind,
    color: Option<(u8, u8, u8)>,
}

/// Одно действие для конкретного контроллера и маски его каналов.
/// Например, канал 1 SP602E — это `mask = 0x01`, канал 2 — `mask = 0x02`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct Target {
    light: usize,
    mask: u8,
}

#[derive(Clone, Debug)]
struct Request {
    targets: Vec<Target>,
    action: Action,
}

struct Banlanx {
    lights: Arc<RwLock<Vec<Light>>>,
    pending_scan: Arc<Mutex<Vec<ScannedLight>>>,
    presets: Arc<RwLock<Vec<Preset>>>,
    pending_preset: Arc<Mutex<Option<PresetDraft>>>,
}

enum Waited {
    Done(Result<String, String>),
    Pending,
}

fn clean_name(raw: &str) -> String {
    raw.trim().chars().filter(|c| !c.is_control()).take(40).collect::<String>()
}

fn model_from_str(model_s: &str) -> Model {
    let up = model_s.to_ascii_uppercase();
    if up.contains("602") || up.contains("608") || up.starts_with("CP") {
        Model::Sp602e
    } else {
        Model::Sp621e
    }
}

fn model_label(model: Model) -> &'static str {
    match model {
        Model::Sp621e => "SP621E",
        Model::Sp602e => "SP602E",
    }
}

fn infer_model_from_name(name: &str) -> Model {
    let up = name.to_ascii_uppercase();
    if up.contains("602") || up.contains("608") || up.starts_with("CP") {
        Model::Sp602e
    } else {
        Model::Sp621e
    }
}

fn empty_channels() -> [String; 4] {
    std::array::from_fn(|_| String::new())
}

/// Номер канала 1–4 → битовая маска протокола SP60xE (1, 2, 4, 8).
fn channel_bit(channel: usize) -> u8 {
    1u8 << (channel.saturating_sub(1).min(3))
}

fn build_light(name: &str, model: Model, mac_raw: &str) -> Option<Light> {
    let name = clean_name(name);
    let key = name_key(&name);
    if name.is_empty() || key.chars().count() < 2 {
        return None;
    }
    let mac = norm_mac(mac_raw)?;
    let stem = name_stem(&key);
    Some(Light { name, key, stem, model, mac, channel_names: empty_channels() })
}

#[cfg(test)]
fn parse_lights(settings: &Map<String, Value>) -> Vec<Light> {
    let Some(Value::Array(rows)) = settings.get("lights") else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for row in rows {
        let Some(o) = row.as_object() else { continue };
        let name = clean_name(o.get("name").and_then(Value::as_str).unwrap_or(""));
        let key = name_key(&name);
        if name.is_empty() || key.chars().count() < 2 {
            continue;
        }
        let model = model_from_str(o.get("model").and_then(Value::as_str).unwrap_or(""));
        let Some(mac) = o.get("mac").and_then(Value::as_str).and_then(norm_mac) else {
            continue;
        };
        if out.iter().any(|l: &Light| l.key == key) {
            eprintln!("banlanx-light: пропущено повторяющееся название «{name}»");
            continue;
        }
        let Some(mut light) = build_light(&name, model, &mac) else { continue };
        if let Some(Value::Array(channels)) = o.get("channels") {
            for (i, value) in channels.iter().take(4).enumerate() {
                light.channel_names[i] = clean_name(value.as_str().unwrap_or(""));
            }
        }
        out.push(light);
    }
    out
}

const AUTO_FILE: &str = "auto_lights.tsv";

/// Формат auto_lights.tsv: MAC, модель, название, [название канала 1..4].
/// Старые файлы из 3 колонок читаются как контроллеры без названий каналов.
fn parse_auto_lights(text: &str) -> Vec<Light> {
    let mut out: Vec<Light> = Vec::new();
    for line in text.lines() {
        let cols: Vec<&str> = line.split('\t').collect();
        if cols.len() < 3 {
            continue;
        }
        let model = model_from_str(cols[1]);
        let Some(mut light) = build_light(cols[2], model, cols[0]) else { continue };
        if out.iter().any(|l| l.mac == light.mac || l.key == light.key) {
            continue;
        }
        for i in 0..4 {
            let Some(raw) = cols.get(3 + i) else { continue };
            let name = clean_name(raw);
            let key = name_key(&name);
            if name.is_empty() || key.chars().count() < 2 {
                continue;
            }
            let conflict_light = light.key == key
                || out.iter().any(|l| {
                    l.key == key
                        || l.channel_names
                            .iter()
                            .any(|c| !c.is_empty() && name_key(c) == key)
                });
            let conflict_own = light.channel_names[..i]
                .iter()
                .any(|c| !c.is_empty() && name_key(c) == key);
            if conflict_light || conflict_own {
                eprintln!("banlanx-light: пропущено повторяющееся название канала «{name}»");
                continue;
            }
            light.channel_names[i] = name;
        }
        out.push(light);
    }
    out
}

fn load_auto_lights() -> Vec<Light> {
    let Ok(text) = std::fs::read_to_string(AUTO_FILE) else {
        return Vec::new();
    };
    parse_auto_lights(&text)
}

fn sanitize_field(raw: &str) -> String {
    raw.chars().filter(|c| !matches!(c, '\t' | '\n' | '\r')).collect()
}

fn auto_lights_text(lights: &[Light]) -> String {
    let mut text = String::new();
    for l in lights {
        text.push_str(&format!("{}\t{}\t{}", l.mac, model_label(l.model), sanitize_field(&l.name)));
        for channel in &l.channel_names {
            text.push('\t');
            text.push_str(&sanitize_field(channel));
        }
        text.push('\n');
    }
    text
}

fn save_auto_lights(lights: &[Light]) -> Result<(), String> {
    std::fs::write(AUTO_FILE, auto_lights_text(lights)).map_err(|e| e.to_string())
}

const PRESET_FILE: &str = "auto_presets.tsv";

/// Создаёт пресет с проверкой названия. Пресет не содержит MAC или имени ленты.
fn make_preset(
    name: &str,
    on: bool,
    color: Option<(u8, u8, u8)>,
    brightness: Option<u8>,
) -> Option<Preset> {
    let name = clean_name(name);
    let key = name_key(&name);
    if name.is_empty() || key.chars().count() < 2 {
        return None;
    }
    let brightness = brightness.map(|b| b.min(100));
    Some(Preset {
        name,
        key,
        on,
        color: if on { color } else { None },
        brightness: if on { brightness } else { None },
    })
}

fn parse_presets(text: &str) -> Vec<Preset> {
    let mut out: Vec<Preset> = Vec::new();
    for line in text.lines() {
        let cols: Vec<&str> = line.split('\t').collect();
        if cols.len() < 4 {
            continue;
        }
        let on = match cols[1].trim().to_ascii_lowercase().as_str() {
            "on" | "1" | "true" => true,
            "off" | "0" | "false" => false,
            _ => continue,
        };
        let color = if cols[2].trim() == "-" || cols[2].trim().is_empty() {
            None
        } else {
            let hex = cols[2].trim();
            if hex.len() != 6 || !hex.bytes().all(|b| b.is_ascii_hexdigit()) {
                continue;
            }
            let parse = |range: std::ops::Range<usize>| u8::from_str_radix(&hex[range], 16).ok();
            match (parse(0..2), parse(2..4), parse(4..6)) {
                (Some(r), Some(g), Some(b)) => Some((r, g, b)),
                _ => continue,
            }
        };
        let brightness = if cols[3].trim() == "-" || cols[3].trim().is_empty() {
            None
        } else {
            match cols[3].trim().parse::<u8>() {
                Ok(pct) if pct <= 100 => Some(pct),
                _ => continue,
            }
        };
        let Some(preset) = make_preset(cols[0], on, color, brightness) else {
            continue;
        };
        if out.iter().any(|p| p.key == preset.key) {
            continue;
        }
        out.push(preset);
    }
    out
}

fn load_presets() -> Vec<Preset> {
    let Ok(text) = std::fs::read_to_string(PRESET_FILE) else {
        return Vec::new();
    };
    parse_presets(&text)
}

/// Формат auto_presets.tsv: название, on/off, цвет RRGGBB или «-», яркость 0–100 или «-».
fn presets_text(presets: &[Preset]) -> String {
    let mut text = String::new();
    for p in presets {
        let color = p
            .color
            .map(|(r, g, b)| format!("{r:02X}{g:02X}{b:02X}"))
            .unwrap_or_else(|| "-".into());
        let brightness = p.brightness.map(|b| b.to_string()).unwrap_or_else(|| "-".into());
        text.push_str(&format!(
            "{}\t{}\t{}\t{}\n",
            sanitize_field(&p.name),
            if p.on { "on" } else { "off" },
            color,
            brightness
        ));
    }
    text
}

fn save_auto_presets(presets: &[Preset]) -> Result<(), String> {
    std::fs::write(PRESET_FILE, presets_text(presets)).map_err(|e| e.to_string())
}

fn preset_action(preset: &Preset) -> Action {
    Action::State {
        on: preset.on,
        color: preset.color,
        brightness: preset.brightness,
    }
}

fn rgb_label(rgb: (u8, u8, u8)) -> String {
    for (value, label) in MANUAL_COLORS {
        if parse_color_tokens(&norm_tokens(value)) == Some(rgb) {
            return (*label).to_owned();
        }
    }
    format!("#{:02X}{:02X}{:02X}", rgb.0, rgb.1, rgb.2)
}

fn preset_summary(preset: &Preset) -> String {
    if !preset.on {
        return "Выключить".into();
    }
    let mut parts = Vec::new();
    if let Some(rgb) = preset.color {
        parts.push(rgb_label(rgb));
    }
    if let Some(pct) = preset.brightness {
        parts.push(format!("яркость {pct}%"));
    }
    if parts.is_empty() {
        "Включить".into()
    } else {
        parts.join(", ")
    }
}

fn preset_names(presets: &[Preset]) -> String {
    if presets.is_empty() {
        "нет сохранённых пресетов".into()
    } else {
        presets.iter().map(|p| p.name.clone()).collect::<Vec<_>>().join(", ")
    }
}

fn preset_options(presets: &[Preset]) -> Vec<Value> {
    presets
        .iter()
        .enumerate()
        .map(|(i, p)| {
            json!({
                "value": i.to_string(),
                "label": cut(&format!("{} — {}", p.name, preset_summary(p)), 120)
            })
        })
        .collect()
}

fn norm_mac(raw: &str) -> Option<String> {
    let hex: String = raw.chars().filter(|c| c.is_ascii_hexdigit()).collect();
    if hex.len() != 12 {
        return None;
    }
    let hex = hex.to_ascii_uppercase();
    Some(hex.as_bytes().chunks(2).map(|c| std::str::from_utf8(c).unwrap()).collect::<Vec<_>>().join(":"))
}

fn norm_tokens(text: &str) -> Vec<String> {
    let s = text.to_lowercase().replace('ё', "е");
    let mut out = String::new();
    for c in s.chars() {
        if c.is_alphanumeric() {
            out.push(c);
        } else {
            out.push(' ');
        }
    }
    out.split_whitespace().map(str::to_owned).collect()
}

fn name_key(name: &str) -> String {
    let s = name.to_lowercase().replace('ё', "е");
    s.chars().filter(|c| c.is_alphanumeric()).collect()
}

fn name_stem(key: &str) -> String {
    // Отбрасываем типичное окончание, чтобы находить слово в косвенных падежах:
    // «стол» -> «стол» (стола), «кровать» -> «кроват» (кровати), «лампа» -> «ламп» (лампы).
    let chars: Vec<char> = key.chars().collect();
    if chars.len() <= 3 {
        return key.to_owned();
    }
    let last = *chars.last().unwrap();
    if matches!(last, 'а' | 'я' | 'о' | 'е' | 'ё' | 'у' | 'ю' | 'ы' | 'и' | 'ь' | 'й') {
        chars[..chars.len() - 1].iter().collect()
    } else {
        key.to_owned()
    }
}

fn is_all_token(t: &str) -> bool {
    matches!(t, "все" | "весь" | "вся" | "всю" | "всех" | "всем" | "всей" | "всего")
}

fn is_all(tokens: &[String]) -> bool {
    tokens.iter().any(|t| is_all_token(t))
}

fn generic_word(t: &str) -> bool {
    t.starts_with("подсветк")
        || t.starts_with("ламп")
        || t.starts_with("лент")
        || matches!(t, "свет" | "света" | "свету" | "светом" | "свете" | "led" | "light" | "lights")
}



fn collapse_doubles(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut prev = None;
    for c in s.chars() {
        if Some(c) != prev {
            out.push(c);
        }
        prev = Some(c);
    }
    out
}

/// Слово из фразы начинается с основы названия (с учётом падежа и удвоенных согласных).
fn token_hits_stem(token: &str, stem: &str) -> bool {
    if stem.chars().count() < 3 {
        return token == stem;
    }
    if token.starts_with(stem) {
        return true;
    }
    let t = collapse_doubles(token);
    let s = collapse_doubles(stem);
    s.chars().count() >= 3 && t.starts_with(&s)
}

/// Совпадение фразы с названием (ленты или канала).
/// Понимает как одно слово («Стол»), так и многословные названия («Подсветка стола»):
/// «выключи подсветку стола», «выключи стол», «цвет стола» и т. п.
fn name_hit(tokens: &[String], name: &str) -> bool {
    let key = name_key(name);
    if key.is_empty() {
        return false;
    }
    let words = norm_tokens(name);
    if words.is_empty() {
        return false;
    }
    if words.len() == 1 {
        let stem = name_stem(&key);
        if tokens.iter().any(|t| token_hits_stem(t, &stem)) {
            return true;
        }
    } else {
        // Вся последовательность слов названия с учётом окончаний.
        let stems: Vec<String> = words.iter().map(|w| name_stem(&name_key(w))).collect();
        if stems.iter().all(|s| !s.is_empty())
            && tokens
                .windows(words.len())
                .any(|window| window.iter().zip(&stems).all(|(token, stem)| token_hits_stem(token, stem)))
        {
            return true;
        }
        // Или одно значимое слово названия: «Подсветка стола» -> «стол», «стола»,
        // «выключи стол». Общие слова вроде «подсветка»/«свет»/«лента» целью не считаются.
        let distinctive = words.iter().any(|w| {
            if generic_word(w) {
                return false;
            }
            let stem = name_stem(&name_key(w));
            stem.chars().count() >= 3 && tokens.iter().any(|t| token_hits_stem(t, &stem))
        });
        if distinctive {
            return true;
        }
    }
    // Сплошное написание без пробелов («подсветкастола»).
    let stem = name_stem(&key);
    if tokens.iter().any(|t| token_hits_stem(t, &stem)) {
        return true;
    }
    // Названия вида «Лента 1»: распознавание может разбить их на два слова.
    let chars: Vec<char> = key.chars().collect();
    let digit_start = chars.iter().rposition(|c| !c.is_ascii_digit()).map(|i| i + 1).unwrap_or(0);
    if digit_start > 0 && digit_start < chars.len() {
        let base: String = chars[..digit_start].iter().collect();
        let digits: String = chars[digit_start..].iter().collect();
        let stem = name_stem(&base);
        if stem.chars().count() >= 3
            && tokens.windows(2).any(|w| token_hits_stem(&w[0], &stem) && w[1].starts_with(&digits))
        {
            return true;
        }
    }
    false
}

fn all_targets(lights: &[Light]) -> Vec<Target> {
    lights
        .iter()
        .enumerate()
        .map(|(i, l)| Target { light: i, mask: l.active_mask() })
        .collect()
}

/// Отображаемое имя для цели: название канала, если выбран один канал, иначе название ленты.
fn target_name(lights: &[Light], target: &Target) -> String {
    let Some(light) = lights.get(target.light) else {
        return "?".into();
    };
    if light.model == Model::Sp602e {
        for channel in 1..=4 {
            if target.mask == channel_bit(channel) && !light.channel_name(channel).is_empty() {
                return light.channel_name(channel).to_owned();
            }
        }
    }
    light.name.clone()
}

fn matched_digit_positions(tokens: &[String], lights: &[Light]) -> Vec<usize> {
    let mut out = Vec::new();
    let mut check_key = |key: &str| {
        let chars: Vec<char> = key.chars().collect();
        let digit_start = chars.iter().rposition(|c| !c.is_ascii_digit()).map(|i| i + 1).unwrap_or(0);
        if digit_start == 0 || digit_start >= chars.len() {
            return;
        }
        let base: String = chars[..digit_start].iter().collect();
        let digits: String = chars[digit_start..].iter().collect();
        let stem = name_stem(&base);
        if stem.chars().count() < 3 {
            return;
        }
        for (i, w) in tokens.windows(2).enumerate() {
            if w[0].starts_with(&stem) && w[1].starts_with(&digits) {
                out.push(i + 1);
            }
        }
    };
    for l in lights {
        if name_hit(tokens, &l.name) {
            check_key(&l.key);
        }
        for channel in &l.channel_names {
            if channel.is_empty() {
                continue;
            }
            let key = name_key(channel);
            if key.chars().count() >= 2 && name_hit(tokens, channel) {
                check_key(&key);
            }
        }
    }
    out
}

fn matches(tokens: &[String], lights: &[Light]) -> Vec<Target> {
    let mut hits: Vec<(Target, String)> = Vec::new();
    for (i, l) in lights.iter().enumerate() {
        if name_hit(tokens, &l.name) {
            hits.push((Target { light: i, mask: l.active_mask() }, l.key.clone()));
        }
        for (ci, channel) in l.channel_names.iter().enumerate() {
            if channel.is_empty() {
                continue;
            }
            let key = name_key(channel);
            if key.chars().count() >= 2 && name_hit(tokens, channel) {
                hits.push((Target { light: i, mask: 1u8 << ci }, key));
            }
        }
    }
    if hits.len() > 1 {
        let snapshot = hits.clone();
        hits.retain(|(_, key)| {
            !snapshot
                .iter()
                .any(|(_, other)| other.len() > key.len() && other.contains(key.as_str()))
        });
    }
    let mut out = Vec::new();
    for (target, _) in hits {
        if !out.contains(&target) {
            out.push(target);
        }
    }
    out
}

fn name_in_use(lights: &[Light], key: &str, exclude: Option<(usize, Option<usize>)>) -> bool {
    for (i, light) in lights.iter().enumerate() {
        let skip_light = matches!(exclude, Some((ei, None)) if ei == i);
        if !skip_light && light.key == key {
            return true;
        }
        for (ci, channel) in light.channel_names.iter().enumerate() {
            if channel.is_empty() {
                continue;
            }
            let skip_channel = matches!(exclude, Some((ei, Some(ec))) if ei == i && ec == ci);
            if !skip_channel && name_key(channel) == key {
                return true;
            }
        }
    }
    false
}

fn available_names(lights: &[Light]) -> String {
    let mut names = Vec::new();
    for light in lights {
        names.push(light.name.clone());
        if light.model == Model::Sp602e {
            for (i, channel) in light.channel_names.iter().enumerate() {
                if !channel.is_empty() {
                    names.push(format!("{channel} (канал {})", i + 1));
                }
            }
        }
    }
    names.join(", ")
}

const COLORS: &[(&str, (u8, u8, u8))] = &[
    ("красн", (255, 0, 0)),
    ("оранж", (255, 110, 0)),
    ("желт", (255, 200, 0)),
    ("зелен", (0, 255, 0)),
    ("голуб", (0, 170, 255)),
    ("син", (0, 60, 255)),
    ("фиолет", (150, 0, 255)),
    ("розов", (255, 40, 150)),
    ("бел", (255, 255, 255)),
    ("бирюз", (0, 230, 200)),
    ("салат", (140, 255, 0)),
    ("пурпур", (255, 0, 180)),
    ("малин", (255, 0, 90)),
    ("лаванд", (170, 140, 255)),
    ("золот", (255, 170, 0)),
    ("тепл", (255, 170, 90)),
    ("холодн", (160, 210, 255)),
    ("red", (255, 0, 0)),
    ("orange", (255, 110, 0)),
    ("yellow", (255, 200, 0)),
    ("green", (0, 255, 0)),
    ("blue", (0, 60, 255)),
    ("purple", (150, 0, 255)),
    ("pink", (255, 40, 150)),
    ("white", (255, 255, 255)),
    ("cyan", (0, 230, 200)),
    ("warm", (255, 170, 90)),
];

fn parse_color_tokens(tokens: &[String]) -> Option<(u8, u8, u8)> {
    for t in tokens {
        if t.len() == 6 && t.bytes().all(|b| b.is_ascii_hexdigit()) && t.bytes().any(|b| b.is_ascii_digit()) {
            let r = u8::from_str_radix(&t[0..2], 16).ok()?;
            let g = u8::from_str_radix(&t[2..4], 16).ok()?;
            let b = u8::from_str_radix(&t[4..6], 16).ok()?;
            return Some((r, g, b));
        }
    }
    for t in tokens {
        for (stem, rgb) in COLORS {
            if t.starts_with(stem) {
                return Some(*rgb);
            }
        }
    }
    let nums: Vec<u16> = tokens
        .iter()
        .filter_map(|t| {
            (!t.is_empty() && t.len() <= 3 && t.bytes().all(|b| b.is_ascii_digit()))
                .then(|| t.parse::<u16>().ok())
                .flatten()
                .filter(|n| *n <= 255)
        })
        .collect();
    if nums.len() == 3 {
        return Some((nums[0] as u8, nums[1] as u8, nums[2] as u8));
    }
    None
}

fn voice_blocked(tokens: &[String]) -> bool {
    // Вопросы, отрицания и отложенные поручения не выполняем мгновенно.
    tokens.iter().any(|t| {
        matches!(
            t.as_str(),
            "не" | "нельзя" | "можно" | "как" | "почему" | "зачем" | "когда" | "какой" | "какая"
                | "какое" | "какие" | "через" | "минут" | "минуту" | "минуты" | "час" | "часа" | "часов"
                | "таймер" | "потом" | "позже" | "утра" | "вечера" | "ночи" | "дня"
        )
    })
}

fn mentions_preset(text: &str) -> bool {
    norm_tokens(text).iter().any(|t| t.starts_with("пресет"))
}

fn parse_voice(text: &str, lights: &[Light]) -> Option<Request> {
    let tokens = norm_tokens(text);
    if tokens.is_empty() || lights.is_empty() {
        return None;
    }
    if voice_blocked(&tokens) {
        return None;
    }
    let mut targets = matches(&tokens, lights);
    // Общая команда без названия ленты действует на все ленты ТОЛЬКО при явном «всё/весь/все».
    // Одиночное «подсветку/свет» может относиться к другому устройству (например, розетке
    // Xiaomi Home «подсветка комната»), поэтому такие фразы не перехватываем.
    if targets.is_empty() && is_all(&tokens) {
        targets = all_targets(lights);
    }
    if targets.is_empty() {
        return None;
    }
    let has_on = tokens.iter().any(|t| t.starts_with("включ") || t.starts_with("вруб") || t.starts_with("зажг"));
    let has_off = tokens.iter().any(|t| {
        t.starts_with("выключ")
            || t.starts_with("отключ")
            || t.starts_with("выруб")
            || t.starts_with("погас")
            || t.starts_with("потуш")
    });
    let color = parse_color_tokens(&tokens);
    let name_digits = matched_digit_positions(&tokens, lights);
    let first_num = tokens
        .iter()
        .enumerate()
        .filter(|(i, _)| !name_digits.contains(i))
        .find_map(|(_, t)| {
            (!t.is_empty() && t.bytes().all(|b| b.is_ascii_digit()))
                .then(|| t.parse::<u32>().ok())
                .flatten()
        });
    let step = if tokens.iter().any(|t| t == "ярче" || t == "поярче") {
        Some(10)
    } else if tokens.iter().any(|t| t == "темнее" || t == "потемнее") {
        Some(-10)
    } else {
        None
    };
    let action = if has_off {
        Action::Off
    } else if let Some((r, g, b)) = color {
        Action::Color(r, g, b)
    } else if let Some(n) = first_num {
        Action::Brightness(n.min(100) as u8)
    } else if let Some(d) = step {
        Action::Step(d)
    } else if has_on {
        Action::On
    } else {
        return None;
    };
    Some(Request { targets, action })
}

/// Убирает из фразы слова, составляющие название пресета, чтобы название пресета
/// (например, «Стол») не воспринималось как цель применения, когда лента/канал названы так же.
fn strip_preset_words(tokens: &[String], key: &str) -> Vec<String> {
    if key.is_empty() {
        return tokens.to_vec();
    }
    for start in 0..tokens.len() {
        let mut joined = String::new();
        for (end, token) in tokens.iter().enumerate().skip(start) {
            joined.push_str(token);
            if joined == key {
                return tokens[..start]
                    .iter()
                    .chain(tokens[end + 1..].iter())
                    .cloned()
                    .collect();
            }
            if joined.len() >= key.len() || !key.starts_with(&joined) {
                break;
            }
        }
    }
    tokens.to_vec()
}

/// Голосовое применение пресета: «примени пресет X», «включи пресет X на столе».
/// Без названия ленты/канала пресет применяется ко всем лентам; для SP602E/CP602E
/// используются только настроенные (названные) каналы.
fn parse_preset_voice(text: &str, lights: &[Light], presets: &[Preset]) -> Option<Request> {
    let tokens = norm_tokens(text);
    if tokens.is_empty() || lights.is_empty() || presets.is_empty() || voice_blocked(&tokens) {
        return None;
    }
    if !tokens.iter().any(|t| t.starts_with("пресет")) {
        return None;
    }
    let joined = tokens.concat();
    let preset = presets
        .iter()
        .filter(|p| joined.contains(&p.key))
        .max_by_key(|p| p.key.chars().count())?;
    let target_tokens = strip_preset_words(&tokens, &preset.key);
    let mut targets = matches(&target_tokens, lights);
    if targets.is_empty() {
        targets = all_targets(lights);
    }
    if targets.is_empty() {
        return None;
    }
    Some(Request { targets, action: preset_action(preset) })
}

fn as_u64_loose(v: &Value) -> Option<u64> {
    v.as_u64()
        .or_else(|| v.as_i64().and_then(|n| (n >= 0).then_some(n as u64)))
        .or_else(|| v.as_f64().and_then(|f| f.is_finite().then(|| f.round().max(0.0) as u64)))
        .or_else(|| {
            v.as_str()
                .and_then(|s| s.trim().trim_end_matches('%').trim().parse::<u64>().ok())
        })
}

fn parse_tool(args: &Value, lights: &[Light], presets: &[Preset]) -> Result<Request, String> {
    let o = args.as_object().ok_or("Неверные аргументы инструмента.")?;
    let device = o.get("device").and_then(Value::as_str).unwrap_or("");
    let action_s = o.get("action").and_then(Value::as_str).unwrap_or("").trim().to_lowercase();
    let mut targets = resolve_tool_device(device, lights)?;
    if let Some(channel_value) = o.get("channel").filter(|v| !v.is_null()) {
        let channel = as_u64_loose(channel_value)
            .filter(|n| (1..=4).contains(n))
            .ok_or("Канал должен быть числом от 1 до 4.")? as usize;
        let bit = channel_bit(channel);
        for target in &mut targets {
            if lights
                .get(target.light)
                .is_some_and(|l| l.model == Model::Sp602e)
            {
                target.mask = bit;
            }
        }
    }
    let action = match action_s.as_str() {
        "on" | "turn_on" | "включить" | "включи" | "вкл" => Action::On,
        "off" | "turn_off" | "выключить" | "выключи" | "выкл" => Action::Off,
        "brightness" | "set_brightness" | "bright" | "яркость" => {
            let Some(b) = o.get("brightness").or_else(|| o.get("value")).and_then(as_u64_loose) else {
                return Err("Укажите яркость от 0 до 100.".into());
            };
            Action::Brightness(b.min(100) as u8)
        }
        "color" | "set_color" | "цвет" => {
            let Some(c) = o.get("color").and_then(Value::as_str) else {
                return Err("Укажите цвет: например, синий, красный, зелёный или #RRGGBB.".into());
            };
            let (r, g, b) = parse_color_tokens(&norm_tokens(c))
                .ok_or("Не понял цвет. Примеры: синий, красный, зелёный, белый, тёплый, #FF6600.")?;
            Action::Color(r, g, b)
        }
        "preset" | "apply_preset" | "пресет" | "применить_пресет" => {
            if presets.is_empty() {
                return Err("Пресеты не сохранены. Создайте их в панели «Пресеты».".into());
            }
            let raw = o.get("preset").and_then(Value::as_str).unwrap_or("").trim();
            if raw.is_empty() {
                return Err("Укажите название пресета в поле preset.".into());
            }
            let preset_tokens = norm_tokens(raw);
            let key = preset_tokens.concat();
            let found = presets
                .iter()
                .find(|p| p.key == key || p.name.eq_ignore_ascii_case(raw))
                .or_else(|| presets.iter().find(|p| name_hit(&preset_tokens, &p.key)));
            let Some(preset) = found else {
                return Err(format!(
                    "Не нашёл пресет «{}». Доступны: {}.",
                    cut(raw, 40),
                    preset_names(presets)
                ));
            };
            preset_action(preset)
        }
        _ => return Err("Неизвестное действие. Используйте on, off, brightness, color или preset.".into()),
    };
    Ok(Request { targets, action })
}

fn resolve_tool_device(raw: &str, lights: &[Light]) -> Result<Vec<Target>, String> {
    if lights.is_empty() {
        return Err("Ленты не настроены. Добавьте их через кнопку «Найти ленты».".into());
    }
    let names = || available_names(lights);
    let tokens = norm_tokens(raw);
    if tokens.is_empty() {
        if lights.len() == 1 {
            return Ok(vec![Target { light: 0, mask: lights[0].active_mask() }]);
        }
        return Err(format!("Укажите название ленты/канала или «все». Настроены: {}.", names()));
    }
    // Сначала ищем конкретную ленту/канал: «Подсветка стола» — это имя ленты,
    // а не общая команда «подсветка», поэтому общие слова проверяем только после этого.
    let hits = matches(&tokens, lights);
    if !hits.is_empty() {
        return Ok(hits);
    }
    let key = tokens.concat();
    for (i, light) in lights.iter().enumerate() {
        if light.key == key {
            return Ok(vec![Target { light: i, mask: light.active_mask() }]);
        }
        if light.model == Model::Sp602e {
            for (ci, channel) in light.channel_names.iter().enumerate() {
                if !channel.is_empty() && name_key(channel) == key {
                    return Ok(vec![Target { light: i, mask: 1u8 << ci }]);
                }
            }
        }
    }
    let all = !tokens.is_empty()
        && tokens.iter().all(|t| {
            generic_word(t)
                || is_all_token(t)
                || matches!(t.as_str(), "all" | "everything" | "lights")
        });
    if all {
        return Ok(all_targets(lights));
    }
    Err(format!("Не нашёл ленту или канал «{}». Доступны: {}.", cut(raw.trim(), 40), names()))
}

fn tool_def() -> Value {
    json!({
        "type": "function",
        "name": "banlanx_light",
        "description": "Управляет подключённой по Bluetooth подсветкой BanlanX (SP621E, SP602E/CP602E): включить, выключить, задать яркость 0–100, цвет или применить сохранённый пресет. Устройство указывается названием ленты или канала (например, стол, зеркало, кровать, стеллаж) либо «все». У SP602E/CP602E можно дополнительно указать номер канала 1–4.",
        "parameters": {
            "type": "object",
            "properties": {
                "device": {
                    "type": "string",
                    "description": "Название ленты или канала из списка «Ленты» либо «все»"
                },
                "action": {
                    "type": "string",
                    "enum": ["on", "off", "brightness", "color", "preset"],
                    "description": "on — включить, off — выключить, brightness — яркость, color — цвет, preset — применить сохранённый пресет"
                },
                "brightness": {
                    "type": "integer",
                    "minimum": 0,
                    "maximum": 100,
                    "description": "Яркость в процентах для action=brightness"
                },
                "color": {
                    "type": "string",
                    "description": "Цвет для action=color: название (синий, красный, зелёный, белый, тёплый…) или #RRGGBB"
                },
                "preset": {
                    "type": "string",
                    "description": "Название сохранённого пресета для action=preset (например, «Тёплый вечер»)"
                },
                "channel": {
                    "type": "integer",
                    "minimum": 1,
                    "maximum": 4,
                    "description": "Номер канала 1–4 для SP602E/CP602E; если не указан, используется название канала или все настроенные каналы"
                }
            },
            "required": ["device", "action"]
        }
    })
}

fn brightness_key(light: &Light, mask: u8) -> String {
    match light.model {
        Model::Sp621e => light.mac.clone(),
        Model::Sp602e => {
            let cnum = if mask == 0 { 0xFF } else { mask };
            format!("{}:{cnum:02X}", light.mac)
        }
    }
}

fn state_brightness(key: &str) -> u8 {
    BRIGHT.lock().ok().and_then(|m| m.get(key).copied()).unwrap_or(50)
}

fn set_brightness(key: &str, pct: u8) {
    if let Ok(mut m) = BRIGHT.lock() {
        m.insert(key.to_owned(), pct.min(100));
    }
}

fn pct_to_level(pct: u8) -> u8 {
    (((pct.min(100) as u16) * 255 + 50) / 100) as u8
}

fn frames_for(light: &Light, mask: u8, action: Action) -> (Vec<Vec<u8>>, Option<u8>) {
    let m = light.model;
    // SP602E/CP602E: четвёртый байт — маска каналов:
    // 0x01 канал 1, 0x02 канал 2, 0x04 канал 3, 0x08 канал 4,
    // 0xFF все каналы; можно передавать комбинацию битов.
    let cnum = if mask == 0 { 0xFF } else { mask };
    let on_frame = || match m {
        Model::Sp602e => vec![0x88, 0x82, 0x02, cnum, 0x01],
        Model::Sp621e => vec![0xA0, 0x62, 0x01, 0x01],
    };
    let off_frame = || match m {
        Model::Sp602e => vec![0x88, 0x82, 0x02, cnum, 0x00],
        Model::Sp621e => vec![0xA0, 0x62, 0x01, 0x00],
    };
    let bright_frame = |level: u8| match m {
        Model::Sp602e => vec![0x88, 0x85, 0x02, cnum, level],
        Model::Sp621e => vec![0xA0, 0x66, 0x01, level],
    };
    let solid_frame = || match m {
        Model::Sp602e => vec![0x88, 0x83, 0x02, cnum, 0x19],
        Model::Sp621e => vec![0xA0, 0x63, 0x01, 0xBE],
    };
    let color_frame = |r: u8, g: u8, b: u8| match m {
        Model::Sp602e => vec![0x88, 0x89, 0x05, cnum, r, g, b, 0xFF],
        Model::Sp621e => vec![0xA0, 0x69, 0x04, r, g, b, 0xFF],
    };
    let key = brightness_key(light, cnum);
    match action {
        Action::On => (vec![on_frame()], None),
        Action::Off => (vec![off_frame()], None),
        Action::Brightness(pct) => (vec![on_frame(), bright_frame(pct_to_level(pct))], Some(pct.min(100))),
        Action::Step(delta) => {
            let pct = (state_brightness(&key) as i16 + delta as i16).clamp(0, 100) as u8;
            (vec![on_frame(), bright_frame(pct_to_level(pct))], Some(pct))
        }
        Action::Color(r, g, b) => (vec![on_frame(), solid_frame(), color_frame(r, g, b)], None),
        Action::State { on: power, color, brightness } => {
            if !power {
                return (vec![off_frame()], None);
            }
            let mut frames = vec![on_frame()];
            if let Some((r, g, b)) = color {
                frames.push(solid_frame());
                frames.push(color_frame(r, g, b));
            }
            if let Some(pct) = brightness {
                // Яркость ставим последней, чтобы она точно применилась после цвета.
                frames.push(bright_frame(pct_to_level(pct)));
            }
            (frames, brightness.map(|pct| pct.min(100)))
        }
    }
}

fn bus_address() -> String {
    if let Ok(address) = std::env::var("DBUS_SYSTEM_BUS_ADDRESS") {
        return address;
    }
    for config in ["/etc/dbus-1/system.conf", "/usr/share/dbus-1/system.conf"] {
        let text = std::fs::read_to_string(config).unwrap_or_default();
        if let Some(address) = text.split("<listen>").nth(1).and_then(|s| s.split("</listen>").next()) {
            return address.trim().to_owned();
        }
    }
    let run = "/run/dbus/system_bus_socket";
    format!("unix:path={}", if std::path::Path::new(run).exists() { run } else { "/var/run/dbus/system_bus_socket" })
}

struct Bus(Connection);

impl Bus {
    async fn open() -> Result<Self, String> {
        let connect = async { zbus::connection::Builder::address(bus_address().as_str()).build().await };
        match timeout(QUICK, connect).await {
            Ok(Ok(conn)) => Ok(Self(conn)),
            Ok(Err(e)) => {
                eprintln!("banlanx-light: D-Bus: {e}");
                Err("Не удалось связаться с Bluetooth Станции.".into())
            }
            Err(_) => Err("Bluetooth Станции не отвечает.".into()),
        }
    }

    async fn call<B>(&self, path: &str, iface: &str, method: &str, body: &B, wait: Duration) -> Result<zbus::Message, String>
    where
        B: serde::Serialize + DynamicType,
    {
        match timeout(wait, self.0.call_method(Some(BLUEZ), path, Some(iface), method, body)).await {
            Ok(Ok(reply)) => Ok(reply),
            Ok(Err(zbus::Error::MethodError(name, text, _))) => Err(format!("{name}: {}", text.unwrap_or_default())),
            Ok(Err(e)) => Err(e.to_string()),
            Err(_) => Err("timeout".into()),
        }
    }

    async fn objects(&self) -> Result<Objects, String> {
        let reply = self.call("/", "org.freedesktop.DBus.ObjectManager", "GetManagedObjects", &(), QUICK).await?;
        reply.body().deserialize().map_err(|e| e.to_string())
    }

    async fn set(&self, path: &str, iface: &str, key: &str, value: Variant<'_>) -> Result<(), String> {
        self.call(path, "org.freedesktop.DBus.Properties", "Set", &(iface, key, value), QUICK)
            .await
            .map(|_| ())
    }

    async fn ensure_adapter(&self) -> Result<String, String> {
        let objs = self.objects().await.map_err(|e| friendly(&e))?;
        let mut adapters: Vec<(String, bool)> = objs
            .iter()
            .filter_map(|(path, ifaces)| {
                let props = ifaces.get(ADAPTER)?;
                Some((path.to_string(), flag(props, "Powered")))
            })
            .collect();
        adapters.sort_by(|a, b| a.0.cmp(&b.0));
        let Some((path, powered)) = adapters.into_iter().next() else {
            return Err("На Станции не найден Bluetooth-адаптер.".into());
        };
        if !powered {
            self.set(&path, ADAPTER, "Powered", true.into())
                .await
                .map_err(|e| friendly(&format!("power {e}")))?;
            sleep(Duration::from_millis(120)).await;
        }
        Ok(path)
    }

    async fn discover(
        &self,
        adapter: &str,
        wait: Duration,
        enough: impl Fn(&Objects) -> bool,
    ) -> Result<Objects, String> {
        let filter = HashMap::from([
            ("Transport", Variant::from("le")),
            ("DuplicateData", Variant::from(true)),
        ]);
        if let Err(e) = self.call(adapter, ADAPTER, "SetDiscoveryFilter", &(filter,), QUICK).await {
            eprintln!("banlanx-light: SetDiscoveryFilter: {e}");
        }
        if let Err(e) = self.call(adapter, ADAPTER, "StartDiscovery", &(), Duration::from_secs(3)).await
            && !e.contains("InProgress")
        {
            eprintln!("banlanx-light: StartDiscovery: {e}");
            return Err(format!("Не удалось начать поиск Bluetooth: {}", friendly(&e)));
        }
        let until = Instant::now() + wait;
        let mut objs = self.objects().await.unwrap_or_default();
        loop {
            sleep(Duration::from_millis(400).min(wait)).await;
            if let Ok(fresh) = self.objects().await {
                objs = fresh;
                if enough(&objs) {
                    break;
                }
            }
            if Instant::now() >= until {
                break;
            }
        }
        let _ = self.call(adapter, ADAPTER, "StopDiscovery", &(), QUICK).await;
        // Даём адаптеру завершить остановку сканирования: иначе первый же Connect сразу
        // после StopDiscovery нередко срывается с le-connection-abort-by-local.
        sleep(Duration::from_millis(220)).await;
        // Не перечитываем объекты после StopDiscovery: BlueZ может успеть убрать только что
        // найденное неспаренное устройство из кэша, и ensure_device вернул бы «не найден».
        Ok(objs)
    }

    async fn ensure_device(&self, adapter: &str, mac: &str) -> Result<Option<(String, Props)>, String> {
        let objs = self.objects().await.map_err(|e| friendly(&e))?;
        if let Some(found) = find_device(&objs, mac) {
            return Ok(Some(found));
        }
        let target = mac.to_owned();
        let objs = self
            .discover(adapter, Duration::from_millis(6000), |o| find_device(o, &target).is_some())
            .await?;
        Ok(find_device(&objs, mac))
    }

    async fn wait_connected(&self, path: &str, wait: Duration) -> bool {
        let until = Instant::now() + wait;
        loop {
            if let Ok(objs) = self.objects().await
                && let Some(props) = props_by_path(&objs, path)
                && flag(props, "Connected")
            {
                return true;
            }
            if Instant::now() >= until {
                return false;
            }
            sleep(Duration::from_millis(150)).await;
        }
    }

    async fn wait_disconnected(&self, path: &str, wait: Duration) -> bool {
        let until = Instant::now() + wait;
        loop {
            if let Ok(objs) = self.objects().await {
                match props_by_path(&objs, path) {
                    None => return true,
                    Some(props) if !flag(props, "Connected") => return true,
                    _ => {}
                }
            }
            if Instant::now() >= until {
                return false;
            }
            sleep(Duration::from_millis(120)).await;
        }
    }

    async fn wait_services(&self, path: &str, wait: Duration) -> bool {
        let until = Instant::now() + wait;
        loop {
            if self.services_resolved(path).await {
                return true;
            }
            if Instant::now() >= until {
                return false;
            }
            sleep(Duration::from_millis(150)).await;
        }
    }

    async fn services_resolved(&self, path: &str) -> bool {
        self.objects()
            .await
            .ok()
            .and_then(|objs| props_by_path(&objs, path).cloned())
            .is_some_and(|props| flag(&props, "ServicesResolved"))
    }

    async fn connect_device(&self, path: &str) -> Result<(), String> {
        match self.call(path, DEVICE, "Connect", &(), Duration::from_secs(6)).await {
            Ok(_) => Ok(()),
            Err(e) if e == "timeout" => {
                // Вызов BlueZ мог завершиться уже после нашего таймаута — проверяем связь.
                if self.wait_connected(path, Duration::from_millis(1200)).await {
                    Ok(())
                } else {
                    Err(e)
                }
            }
            Err(e) if e.contains("Already") || e.contains("InProgress") => {
                if self.wait_connected(path, Duration::from_millis(3500)).await {
                    Ok(())
                } else {
                    Err(e)
                }
            }
            Err(e) => Err(e),
        }
    }

    async fn char_path(&self, dev_path: &str) -> Result<Option<(String, Vec<String>)>, String> {
        let objs = self.objects().await.map_err(|e| friendly(&e))?;
        let prefix = format!("{dev_path}/");
        let mut fallback = None;
        for (path, ifaces) in &objs {
            if !path.as_str().starts_with(&prefix) {
                continue;
            }
            let Some(props) = ifaces.get(GATT_CHRC) else { continue };
            let compact = str_prop(props, "UUID").to_ascii_lowercase().replace('-', "");
            let flags: Vec<String> = match props.get("Flags").map(|v| &**v) {
                Some(Variant::Array(a)) => a
                    .iter()
                    .filter_map(|v| if let Variant::Str(s) = v { Some(s.to_ascii_lowercase()) } else { None })
                    .collect(),
                _ => Vec::new(),
            };
            // BanlanX встречается как со стандартной базой 0000ffe1…, так и с 5833ffe1…,
            // а BlueZ может вернуть короткий UUID «ffe1».
            let ffe1 = compact == "ffe1"
                || compact.starts_with("0000ffe1")
                || compact.starts_with("5833ffe1");
            if ffe1 {
                return Ok(Some((path.to_string(), flags)));
            }
            if fallback.is_none()
                && flags.iter().any(|f| f == "write" || f == "write-without-response")
            {
                fallback = Some((path.to_string(), flags));
            }
        }
        Ok(fallback)
    }

    async fn start_notify(&self, chp: &str, flags: &[String]) {
        // BanlanX ffe1 одновременно является характеристикой уведомлений.
        // Рабочее Android-приложение и UniLED подписываются на неё перед командами.
        if !flags.iter().any(|f| f == "notify" || f == "indicate") {
            return;
        }
        match self.call(chp, GATT_CHRC, "StartNotify", &(), Duration::from_secs(2)).await {
            Ok(_) => sleep(Duration::from_millis(150)).await,
            Err(e) => {
                eprintln!("banlanx-light: StartNotify: {e}");
                // BlueZ мог ещё не закончить операцию — дадим ей завершиться,
                // а запись ниже при необходимости повторим после InProgress.
                sleep(Duration::from_millis(250)).await;
            }
        }
    }

    async fn write_frame(&self, chp: &str, flags: &[String], bytes: Vec<u8>) -> Result<(), String> {
        // Пишем с подтверждением (request), если характеристика это умеет; иначе — command.
        // При таймауте не повторяем на той же характеристике: BlueZ оставит операцию
        // висеть до разрыва связи, и следующие WriteValue будут получать InProgress.
        let modes = write_modes(flags);
        let mut last = String::new();
        for mode in modes {
            for attempt in 0..2u64 {
                let mut opts: HashMap<String, Variant<'_>> = HashMap::new();
                opts.insert("type".into(), Variant::from(mode));
                match self
                    .call(chp, GATT_CHRC, "WriteValue", &(bytes.clone(), opts), Duration::from_secs(4))
                    .await
                {
                    Ok(_) => return Ok(()),
                    Err(e) => {
                        let low = e.to_ascii_lowercase();
                        if low.contains("timeout") || low.contains("timed out") {
                            return Err("timeout".into());
                        }
                        let busy = low.contains("inprogress") || low.contains("already") || low.contains("busy");
                        last = e;
                        if busy && attempt == 0 {
                            sleep(Duration::from_millis(150)).await;
                            continue;
                        }
                        break;
                    }
                }
            }
            if !last.is_empty() {
                let low = last.to_ascii_lowercase();
                if !(low.contains("inprogress") || low.contains("already") || low.contains("busy")) {
                    break;
                }
            }
        }
        Err(last)
    }

    async fn connect_ready(&self, adapter: &str, mac: &str, model: Model) -> Result<String, String> {
        let Some((mut dpath, dev_props)) = self.ensure_device(adapter, mac).await? else {
            return Err(
                "контроллер не найден рядом. Проверьте, что лента включена в сеть, и закройте приложение BanlanX на телефоне."
                    .into(),
            );
        };
        // Помечаем контроллер доверенным (Trusted): тогда BlueZ сохраняет устройство и его
        // GATT-базу между сессиями, и следующие команды не требуют повторного поиска и
        // повторного разрешения сервисов (у SP602E свежее разрешение GATT — отдельная боль).
        if !flag(&dev_props, "Trusted")
            && let Err(e) = self.set(&dpath, DEVICE, "Trusted", true.into()).await
        {
            eprintln!("banlanx-light: {mac}: не удалось установить Trusted: {e}");
        }
        // Есть ли в BlueZ уже закэшированная GATT-база этого устройства (характеристика ffe1).
        let had_gatt = matches!(self.char_path(&dpath).await, Ok(Some(_)));
        // Сессию держим открытой: если BlueZ сообщает Connected, переподключаться не нужно.
        if flag(&dev_props, "Connected") {
            return Ok(dpath);
        }

        let mut connected = false;
        let mut last_err = String::new();
        for attempt in 0..5 {
            match self.connect_device(&dpath).await {
                Ok(()) => {
                    connected = true;
                    break;
                }
                Err(e) => {
                    eprintln!("banlanx-light: {mac}: попытка подключения {} не удалась: {e}", attempt + 1);
                    last_err = e;
                    if attempt == 4 {
                        break;
                    }
                    // Не запускаем полный поиск на каждую неудачу: обычно это кратковременный
                    // le-connection-abort-by-local (контроллер ещё не готов после разрыва),
                    // и достаточно повторить Connect после паузы.
                    sleep(Duration::from_millis(600 + attempt as u64 * 400)).await;
                    let still_known = self.objects().await.ok().and_then(|objs| find_device(&objs, mac)).is_some();
                    if !still_known {
                        let _ = self.discover(adapter, Duration::from_millis(2500), |o| find_device(o, mac).is_some()).await;
                        if let Ok(objs) = self.objects().await
                            && let Some((p, props)) = find_device(&objs, mac)
                        {
                            dpath = p;
                            if flag(&props, "Connected") {
                                connected = true;
                                break;
                            }
                        }
                    }
                    if self.wait_connected(&dpath, Duration::from_millis(150)).await {
                        connected = true;
                        break;
                    }
                }
            }
        }
        if !connected {
            let _ = self.call(&dpath, DEVICE, "Disconnect", &(), QUICK).await;
            return Err(friendly(&last_err));
        }
        // Особенность SP602E/CP602E: на первом подключении после свежего GATT-обнаружения
        // BlueZ зависает на WriteValue с типом request (до таймаута), а после переподключения
        // с уже закэшированной GATT-базой запись проходит штатно. Делаем один прогрев:
        // дожидаемся разрешения сервисов, отключаемся и подключаемся заново.
        if model == Model::Sp602e && !had_gatt {
            let _ = self.wait_services(&dpath, Duration::from_millis(3000)).await;
            let _ = self.call(&dpath, DEVICE, "Disconnect", &(), Duration::from_secs(6)).await;
            let _ = self.wait_disconnected(&dpath, Duration::from_secs(3)).await;
            sleep(Duration::from_millis(700)).await;
            let mut again = false;
            for attempt in 0..5 {
                match self.connect_device(&dpath).await {
                    Ok(()) => {
                        again = true;
                        break;
                    }
                    Err(e) => {
                        eprintln!(
                            "banlanx-light: {mac}: переподключение SP60xE {} не удалось: {e}",
                            attempt + 1
                        );
                        if attempt < 4 {
                            sleep(Duration::from_millis(500 + attempt as u64 * 400)).await;
                        }
                    }
                }
            }
            if !again && !self.wait_connected(&dpath, Duration::from_millis(600)).await {
                return Err("не удалось переподключиться к контроллеру SP60xE. Повторите команду.".into());
            }
            let _ = self.wait_services(&dpath, Duration::from_millis(3000)).await;
            eprintln!("banlanx-light: {mac}: SP60xE — прогрел GATT переподключением");
        }
        eprintln!("banlanx-light: {mac}: подключено, удерживаю связь {} с после последней команды", SESSION_IDLE.as_secs());
        Ok(dpath)
    }

    async fn apply_connected(&self, dpath: &str, light: &Light, mask: u8, action: Action) -> Result<(), String> {
        let mut ch = None;
        // Ждём, пока BlueZ завершит разрешение GATT-сервисов.
        for i in 0..32 {
            if let Some(found) = self.char_path(dpath).await? {
                // Не начинаем GATT-операции, пока BlueZ не закончит разрешение сервисов:
                // иначе StartNotify/WriteValue нередко зависают с таймаутом или InProgress.
                if self.services_resolved(dpath).await || i >= 24 {
                    ch = Some(found);
                    break;
                }
            }
            if i < 31 {
                sleep(Duration::from_millis(250)).await;
            }
        }
        let Some((chp, flags)) = ch else {
            return Err("контроллер подключился, но сервис управления ffe1 не найден.".into());
        };
        let is_sp60 = light.model == Model::Sp602e;
        // У SP602E/CP602E StartNotify на ffe1 на BlueZ Станции зависает и блокирует запись,
        // а для команд Write With Response уведомления не нужны.
        if !is_sp60 {
            self.start_notify(&chp, &flags).await;
        }
        let cnum = if mask == 0 { 0xFF } else { mask };
        let bright_key = brightness_key(light, cnum);
        let (frames, new_brightness) = frames_for(light, cnum, action);
        let total = frames.len();
        for (idx, frame) in frames.into_iter().enumerate() {
            self.write_frame(&chp, &flags, frame).await.map_err(|e| friendly(&e))?;
            if idx + 1 < total {
                // Между кадрами SP60xE небольшая пауза: запись идёт с подтверждением,
                // пауза нужна лишь чтобы контроллер успел применить предыдущий кадр.
                let gap = if is_sp60 {
                    if idx == 0 { 180 } else { 120 }
                } else {
                    45
                };
                sleep(Duration::from_millis(gap)).await;
            }
        }
        // Запрос состояния 88 8F 00 для SP60xE не отправляем: плагин не подписан на
        // уведомления SP60xE и всё равно не читает ответ, а лишняя запись тормозит команду.
        sleep(Duration::from_millis(if is_sp60 { 80 } else { 120 })).await;
        if let Some(pct) = new_brightness {
            set_brightness(&bright_key, pct);
        }
        Ok(())
    }

    async fn apply(&self, adapter: &str, light: &Light, mask: u8, action: Action) -> Result<(), String> {
        let mac = light.mac.clone();
        for attempt in 0..2 {
            let dpath = self.connect_ready(adapter, &mac, light.model).await?;
            match self.apply_connected(&dpath, light, mask, action).await {
                Ok(()) => {
                    touch_session(&mac);
                    schedule_disconnect(mac);
                    return Ok(());
                }
                Err(e) => {
                    if attempt == 0 && is_connection_lost(&e) {
                        eprintln!("banlanx-light: {}: связь потеряна ({e}), переподключаюсь…", light.name);
                        // Даём BlueZ завершить разрыв, чтобы зависшая GATT-операция сбросилась.
                        let _ = self.call(&dpath, DEVICE, "Disconnect", &(), Duration::from_secs(6)).await;
                        let _ = self.wait_disconnected(&dpath, Duration::from_secs(3)).await;
                        sleep(Duration::from_millis(800)).await;
                        continue;
                    }
                    touch_session(&mac);
                    schedule_disconnect(mac);
                    return Err(e);
                }
            }
        }
        touch_session(&mac);
        schedule_disconnect(mac);
        Err("не удалось выполнить команду после переподключения.".into())
    }
}

fn write_modes(flags: &[String]) -> [&'static str; 2] {
    // BanlanX ffe1: сначала запись с подтверждением (request). Если характеристика
    // умеет только write-without-response, начинаем с command.
    let has_request = flags.iter().any(|f| f == "write");
    let has_command = flags.iter().any(|f| f == "write-without-response");
    if has_request || !has_command {
        ["request", "command"]
    } else {
        ["command", "request"]
    }
}

fn find_device(objs: &Objects, mac: &str) -> Option<(String, Props)> {
    for (path, ifaces) in objs {
        let Some(props) = ifaces.get(DEVICE) else { continue };
        if str_prop(props, "Address").eq_ignore_ascii_case(mac) {
            return Some((path.to_string(), props.clone()));
        }
    }
    None
}

fn props_by_path<'a>(objs: &'a Objects, path: &str) -> Option<&'a Props> {
    objs.iter()
        .find(|(p, _)| p.as_str() == path)
        .and_then(|(_, ifaces)| ifaces.get(DEVICE))
}

fn str_prop<'a>(props: &'a Props, key: &str) -> &'a str {
    match props.get(key).map(|v| &**v) {
        Some(Variant::Str(s)) => s.as_str(),
        _ => "",
    }
}

fn flag(props: &Props, key: &str) -> bool {
    matches!(props.get(key).map(|v| &**v), Some(Variant::Bool(true)))
}

fn friendly(e: &str) -> String {
    let low = e.to_ascii_lowercase();
    if e == "timeout" || low.contains("timed out") {
        return "контроллер не ответил вовремя. Проверьте питание ленты и закройте приложение BanlanX на телефоне.".into();
    }
    if low.contains("blocked") || low.contains("rfkill") {
        return "Bluetooth на Станции выключен или заблокирован.".into();
    }
    if low.contains("doesnotexist") || low.contains("not found") || low.contains("notfound") {
        return "контроллер не найден рядом. Проверьте, что лента включена в сеть.".into();
    }
    if low.contains("inprogress") || low.contains("already") {
        return "подключение уже идёт, повторите через пару секунд.".into();
    }
    if low.contains("notconnected") || low.contains("not connected") {
        return "контроллер неожиданно отключился, повторите команду.".into();
    }
    if low.contains("notready") {
        return "Bluetooth ещё не готов, повторите через пару секунд.".into();
    }
    if low.contains("connectionattemptfailed") || low.contains("page") || low.contains("failed") {
        return "не удалось подключиться к контроллеру. Закройте приложение BanlanX на телефоне и повторите.".into();
    }
    if low.contains("notpermitted") || low.contains("notauthorized") || low.contains("notsupported") || low.contains("invalid") {
        return "контроллер отклонил команду или Bluetooth недоступен.".into();
    }
    if low.contains("bluez") || low.contains("dbus") {
        return "Bluetooth Станции не отвечает.".into();
    }
    format!("ошибка Bluetooth: {}", cut(e.trim(), 120))
}

fn cut(s: &str, max: usize) -> String {
    let n = s.chars().count();
    if n <= max {
        return s.to_owned();
    }
    let mut out: String = s.chars().take(max.saturating_sub(1)).collect();
    out.push('…');
    out
}

fn has_banlanx_manufacturer(props: &Props) -> bool {
    match props.get("ManufacturerData").map(|v| &**v) {
        Some(Variant::Dict(entries)) => {
            entries.iter().any(|(key, _)| matches!(key, Variant::U16(id) if *id == 0x5053))
        }
        _ => false,
    }
}

fn variant_first_byte(value: &Variant<'_>) -> Option<u8> {
    match value {
        Variant::Variant(inner) => variant_first_byte(inner),
        Variant::U8(v) => Some(*v),
        Variant::U16(v) => Some(*v as u8),
        Variant::I16(v) => Some(*v as u8),
        Variant::U32(v) => Some(*v as u8),
        Variant::Array(items) => items.inner().iter().find_map(variant_first_byte),
        _ => None,
    }
}

fn manufacturer_code(props: &Props) -> Option<u8> {
    let Some(Variant::Dict(entries)) = props.get("ManufacturerData").map(|v| &**v) else {
        return None;
    };
    for (key, value) in entries.iter() {
        if !matches!(key, Variant::U16(id) if *id == 0x5053) {
            continue;
        }
        if let Some(code) = variant_first_byte(value) {
            return Some(code);
        }
    }
    None
}

fn banlanx_model_hint(props: &Props) -> Option<Model> {
    // BanlanX manufacturer data (company 0x5053) начинается с кода модели:
    // 0x02/0x05 — SP602E/SP608E (протокол 88), 0x0d/0x16 — SP621E (протокол A0).
    match manufacturer_code(props) {
        Some(0x02) | Some(0x05) => Some(Model::Sp602e),
        Some(0x0d) | Some(0x16) => Some(Model::Sp621e),
        _ => None,
    }
}

fn clean_visible(s: &str) -> String {
    s.chars().filter(|c| !c.is_control()).collect::<String>().trim().to_owned()
}

type FoundMap = BTreeMap<String, (String, Model)>;

fn scan_parts(objs: &Objects, lights: &[Light]) -> (FoundMap, Vec<(bool, String, String)>) {
    let mut found: FoundMap = BTreeMap::new();
    let mut nearby: Vec<(bool, String, String)> = Vec::new();
    for ifaces in objs.values() {
        let Some(props) = ifaces.get(DEVICE) else { continue };
        let mac = str_prop(props, "Address").to_ascii_uppercase();
        if mac.is_empty() {
            continue;
        }
        let name = clean_visible(str_prop(props, "Name"));
        let alias = clean_visible(str_prop(props, "Alias"));
        let display = if !name.is_empty() {
            name
        } else if !alias.is_empty() && !alias.eq_ignore_ascii_case(&mac) {
            alias
        } else {
            String::new()
        };
        let uuids: Vec<String> = match props.get("UUIDs").map(|v| &**v) {
            Some(Variant::Array(a)) => a
                .iter()
                .filter_map(|v| if let Variant::Str(s) = v { Some(s.to_lowercase()) } else { None })
                .collect(),
            _ => Vec::new(),
        };
        let display_up = display.to_ascii_uppercase();
        let looks_banlanx = display_up.starts_with("SP")
            || display_up.starts_with("CP")
            || display.to_lowercase().contains("banlanx")
            || uuids.iter().any(|u| u.contains("ffe0") || u.contains("e0ff"))
            || has_banlanx_manufacturer(props)
            || lights.iter().any(|l| l.mac.eq_ignore_ascii_case(&mac));
        let short = cut(&display, 28);
        let hint = banlanx_model_hint(props);
        let model = hint.unwrap_or_else(|| infer_model_from_name(&display));
        if looks_banlanx {
            found
                .entry(mac.clone())
                .and_modify(|(n, m)| {
                    if n.is_empty() && !short.is_empty() {
                        *n = short.clone();
                    }
                    if hint.is_some() {
                        *m = model;
                    }
                })
                .or_insert_with(|| (short.clone(), model));
        }
        nearby.push((looks_banlanx, mac, short));
    }
    (found, nearby)
}

#[cfg(test)]
fn scan_message(objs: &Objects, lights: &[Light]) -> String {
    let (found, nearby) = scan_parts(objs, lights);
    scan_message_from_parts(&found, nearby)
}

fn scan_message_from_parts(found: &FoundMap, mut nearby: Vec<(bool, String, String)>) -> String {
    if !found.is_empty() {
        let mut text = String::from("Найдено: ");
        for (i, (mac, (name, _))) in found.iter().take(8).enumerate() {
            if i > 0 {
                text.push_str("; ");
            }
            text.push_str(mac);
            if !name.is_empty() {
                text.push_str(" — ");
                text.push_str(name);
            }
        }
        if found.len() > 8 {
            text.push_str("; …");
        }
        return cut(&text, 480);
    }
    if !nearby.is_empty() {
        // Контроллеры BanlanX могут не отдавать имя или фирменный UUID до подключения.
        // Показываем всё, что увидел Bluetooth, чтобы можно было вписать MAC вручную.
        nearby.sort_by(|a, b| b.0.cmp(&a.0).then_with(|| a.2.is_empty().cmp(&b.2.is_empty())).then_with(|| a.1.cmp(&b.1)));
        let mut text = format!("BanlanX не найдены. Рядом видно устройств: {}. ", nearby.len());
        for (i, (_, mac, name)) in nearby.iter().take(6).enumerate() {
            if i > 0 {
                text.push_str("; ");
            }
            text.push_str(mac);
            if !name.is_empty() {
                text.push_str(" — ");
                text.push_str(name);
            }
        }
        if nearby.len() > 6 {
            text.push_str("; …");
        }
        return cut(&format!("{text}. Проверьте питание лент и закройте приложение BanlanX."), 480);
    }
    "Bluetooth-поиск не нашёл рядом ни одного устройства. Проверьте, что ленты включены в сеть, и повторите поиск.".into()
}

async fn run_request(lights: Arc<RwLock<Vec<Light>>>, req: Request) -> Result<String, String> {
    let _guard = OPS.lock().await;
    let targets: Vec<(Light, u8, String)> = {
        let guard = lights.read().map_err(|_| "Настройки недоступны.")?;
        req.targets
            .iter()
            .filter_map(|target| {
                guard.get(target.light).cloned().map(|light| {
                    let display = target_name(&guard, target);
                    (light, target.mask, display)
                })
            })
            .collect()
    };
    if targets.is_empty() {
        return Err("Список лент пуст. Нажмите «Найти ленты» и добавьте контроллеры.".into());
    }
    let bus = Bus::open().await?;
    let adapter = bus.ensure_adapter().await?;
    let mut ok = Vec::new();
    let mut fail = Vec::new();
    // Сначала быстрые SP621E, затем SP602E/CP602E: если 602-й подключается дольше,
    // остальные ленты уже переключатся, не дожидаясь его.
    let mut order: Vec<usize> = (0..targets.len()).collect();
    order.sort_by_key(|&i| matches!(targets[i].0.model, Model::Sp602e));
    for i in order {
        let (light, mask, display) = &targets[i];
        match bus.apply(&adapter, light, *mask, req.action).await {
            Ok(()) => ok.push(display.clone()),
            Err(e) => {
                eprintln!("banlanx-light: {}: {e}", display);
                fail.push(format!("{}: {}", display, e));
            }
        }
    }
    if fail.is_empty() {
        Ok(format!("Готово: {}.", ok.join(", ")))
    } else {
        Err(cut(&format!("Не получилось: {}", fail.join("; ")), 280))
    }
}

async fn run_wait(lights: Arc<RwLock<Vec<Light>>>, req: Request, wait: Duration) -> Waited {
    let mut handle = tokio::spawn(async move { run_request(lights, req).await });
    match timeout(wait, &mut handle).await {
        Ok(Ok(res)) => Waited::Done(res),
        Ok(Err(e)) => Waited::Done(Err(format!("сбой выполнения: {e}"))),
        Err(_) => Waited::Pending,
    }
}

async fn scan_ble(lights: Vec<Light>) -> Result<(String, Vec<ScannedLight>), String> {
    let _guard = OPS.lock().await;
    let bus = Bus::open().await?;
    let adapter = bus.ensure_adapter().await?;
    let objs = bus.discover(&adapter, Duration::from_secs(8), |_| false).await?;
    let (found, nearby) = scan_parts(&objs, &lights);
    let scanned: Vec<ScannedLight> = found
        .iter()
        .map(|(mac, (label, model))| ScannedLight {
            mac: mac.clone(),
            label: label.clone(),
            model: *model,
        })
        .collect();
    let msg = scan_message_from_parts(&found, nearby);
    Ok((msg, scanned))
}

fn optimistic_reply(lights: &[Light], req: &Request) -> String {
    let names = req
        .targets
        .iter()
        .map(|target| target_name(lights, target))
        .collect::<Vec<_>>()
        .join(", ");
    match req.action {
        Action::On => format!("Включаю: {names}."),
        Action::Off => format!("Выключаю: {names}."),
        Action::Brightness(p) => format!("Яркость {p}%: {names}."),
        Action::Step(d) if d >= 0 => format!("Делаю ярче: {names}."),
        Action::Step(_) => format!("Делаю темнее: {names}."),
        Action::Color(..) => format!("Меняю цвет: {names}."),
        Action::State { .. } => format!("Применяю пресет: {names}."),
    }
}

impl Plugin for Banlanx {
    fn request(&self, method: &str, params: Value) -> Response<'_> {
        let method = method.to_owned();
        Box::pin(async move {
            match method.as_str() {
                "command" => self.command(params).await,
                "tool" => self.tool(params).await,
                "panel.action" => self.panel_action(params).await,
                _ => Ok(Value::Null),
            }
        })
    }

    fn tools(&self) -> Vec<Value> {
        vec![tool_def()]
    }

    fn configure(&self, _settings: Map<String, Value>) {
        let lights = load_auto_lights();
        let presets = load_presets();
        eprintln!(
            "banlanx-light: настроено лент: {}, пресетов: {}",
            lights.len(),
            presets.len()
        );
        if let Ok(mut guard) = self.lights.write() {
            *guard = lights;
        }
        if let Ok(mut guard) = self.presets.write() {
            *guard = presets;
        }
        if let Ok(mut guard) = self.pending_preset.lock() {
            *guard = None;
        }
    }
}

fn channel_desc(light: &Light, channel: usize) -> String {
    let name = light.channel_name(channel);
    if name.is_empty() {
        format!("канал {channel} ленты «{}»", light.name)
    } else {
        format!("канал {channel} «{name}» ленты «{}»", light.name)
    }
}

fn parse_channel_step(step: &str, prefix: &str) -> Option<(usize, usize)> {
    let rest = step.strip_prefix(prefix)?;
    let (idx_s, channel_s) = rest.split_once('-')?;
    let idx = idx_s.parse::<usize>().ok()?;
    let channel = channel_s.parse::<usize>().ok()?;
    (1..=4).contains(&channel).then_some((idx, channel))
}

fn brightness_options() -> Vec<Value> {
    [0u8, 10, 25, 50, 75, 100]
        .into_iter()
        .map(|p| json!({ "value": p.to_string(), "label": format!("{p}%") }))
        .collect()
}

fn color_options() -> Vec<Value> {
    MANUAL_COLORS
        .iter()
        .map(|(name, label)| json!({ "value": name, "label": label }))
        .collect()
}

impl Banlanx {
    fn snapshot(&self) -> Vec<Light> {
        self.lights.read().map(|g| g.clone()).unwrap_or_default()
    }

    fn presets_snapshot(&self) -> Vec<Preset> {
        self.presets.read().map(|g| g.clone()).unwrap_or_default()
    }

    fn pending_draft(&self) -> Option<PresetDraft> {
        self.pending_preset.lock().ok().and_then(|g| g.clone())
    }

    fn set_draft(&self, draft: Option<PresetDraft>) {
        if let Ok(mut guard) = self.pending_preset.lock() {
            *guard = draft;
        }
    }

    fn store_presets(&self, presets: Vec<Preset>) -> Result<(), String> {
        save_auto_presets(&presets)?;
        if let Ok(mut guard) = self.presets.write() {
            *guard = presets;
        }
        Ok(())
    }

    fn add_preset(&self, preset: Preset) -> Result<(), String> {
        let mut presets = self.presets_snapshot();
        if presets.iter().any(|p| p.key == preset.key) {
            return Err(format!("Пресет с названием «{}» уже есть.", preset.name));
        }
        presets.push(preset);
        self.store_presets(presets)
    }

    fn presets_list_prompt(&self, message: Option<&str>) -> Value {
        let presets = self.presets_snapshot();
        let mut options: Vec<Value> = presets
            .iter()
            .enumerate()
            .map(|(i, p)| {
                json!({
                    "value": format!("p-{i}"),
                    "label": cut(&format!("{} — {}", p.name, preset_summary(p)), 120)
                })
            })
            .collect();
        options.push(json!({"value": "new", "label": "＋ Сохранить новый пресет…"}));
        let label = if presets.is_empty() {
            "Пресетов пока нет — сохраните первый"
        } else {
            "Пресеты — выберите для применения или настройки"
        };
        let mut out = json!({
            "prompt": {
                "step": "preset-pick",
                "type": "select",
                "label": label,
                "options": options
            }
        });
        if let Some(msg) = message && let Some(obj) = out.as_object_mut() {
            obj.insert("message".into(), json!(cut(msg, 480)));
        }
        out
    }

    fn preset_menu_prompt(&self, idx: usize, preset: &Preset) -> Value {
        json!({
            "prompt": {
                "step": format!("preset-menu-{idx}"),
                "type": "select",
                "label": cut(&format!("Пресет «{}» — {}", preset.name, preset_summary(preset)), 120),
                "options": [
                    {"value": "apply-all", "label": "Применить ко всем лентам"},
                    {"value": "apply-light", "label": "Применить к одной ленте…"},
                    {"value": "rename", "label": "Переименовать…"},
                    {"value": "delete", "label": "Удалить пресет"}
                ]
            }
        })
    }

    fn preset_name_prompt(&self, message: Option<&str>) -> Value {
        let mut out = json!({
            "prompt": {
                "step": "preset-newname",
                "type": "text",
                "label": "Название нового пресета (например, «Тёплый вечер»)"
            }
        });
        if let Some(msg) = message && let Some(obj) = out.as_object_mut() {
            obj.insert("message".into(), json!(cut(msg, 480)));
        }
        out
    }

    fn preset_kind_prompt(&self, draft: &PresetDraft) -> Value {
        json!({
            "prompt": {
                "step": "preset-kind",
                "type": "select",
                "label": cut(&format!("Что сохранить в пресет «{}»?", draft.name), 120),
                "options": [
                    {"value": "both", "label": "Цвет и яркость…"},
                    {"value": "color", "label": "Только цвет…"},
                    {"value": "bright", "label": "Только яркость…"},
                    {"value": "off", "label": "Выключить (без света)"}
                ]
            }
        })
    }

    fn preset_color_prompt(&self, message: Option<&str>) -> Value {
        let mut options = color_options();
        options.push(json!({"value": "custom", "label": "Другой цвет (HEX)…"}));
        let mut out = json!({
            "prompt": {
                "step": "preset-color",
                "type": "select",
                "label": "Цвет для пресета",
                "options": options
            }
        });
        if let Some(msg) = message && let Some(obj) = out.as_object_mut() {
            obj.insert("message".into(), json!(cut(msg, 480)));
        }
        out
    }

    fn preset_hex_prompt(&self, draft: &PresetDraft, message: Option<&str>) -> Value {
        let mut out = json!({
            "prompt": {
                "step": "preset-hex",
                "type": "text",
                "label": cut(&format!("Цвет для пресета «{}» в формате #RRGGBB", draft.name), 120)
            }
        });
        if let Some(msg) = message && let Some(obj) = out.as_object_mut() {
            obj.insert("message".into(), json!(cut(msg, 480)));
        }
        out
    }

    fn preset_bright_prompt(&self, message: Option<&str>) -> Value {
        let mut out = json!({
            "prompt": {
                "step": "preset-bright",
                "type": "select",
                "label": "Яркость для пресета",
                "options": brightness_options()
            }
        });
        if let Some(msg) = message && let Some(obj) = out.as_object_mut() {
            obj.insert("message".into(), json!(cut(msg, 480)));
        }
        out
    }

    fn finish_preset(&self, draft: PresetDraft, brightness: Option<u8>) -> Value {
        let key = name_key(&draft.name);
        let (on, color, bright) = match draft.kind {
            PresetKind::Both => (true, draft.color, brightness),
            PresetKind::Color => (true, draft.color, None),
            PresetKind::Brightness => (true, None, brightness),
            PresetKind::Off => (false, None, None),
        };
        let preset = Preset { name: draft.name.clone(), key, on, color, brightness: bright };
        let summary = preset_summary(&preset);
        self.set_draft(None);
        match self.add_preset(preset) {
            Ok(()) => self.presets_list_prompt(Some(&format!(
                "Пресет «{}» сохранён: {}.",
                draft.name, summary
            ))),
            Err(e) => self.presets_list_prompt(Some(&e)),
        }
    }

    async fn presets_action(&self, step: &str, value: &str) -> Result<Value, String> {
        if step.is_empty() {
            return Ok(self.presets_list_prompt(None));
        }
        if step == "preset-pick" {
            if value == "new" {
                self.set_draft(None);
                return Ok(self.preset_name_prompt(None));
            }
            let Some(idx) = value.strip_prefix("p-").and_then(|s| s.parse::<usize>().ok()) else {
                return Ok(self.presets_list_prompt(Some("Выберите пресет из списка.")));
            };
            let presets = self.presets_snapshot();
            let Some(preset) = presets.get(idx) else {
                return Ok(self.presets_list_prompt(Some("Пресет не найден — возможно, список изменился.")));
            };
            return Ok(self.preset_menu_prompt(idx, preset));
        }
        if step == "preset-newname" {
            let name = clean_name(value);
            let key = name_key(&name);
            if key.chars().count() < 2 {
                return Ok(self.preset_name_prompt(Some(
                    "Слишком короткое название. Введите хотя бы 2 буквы.",
                )));
            }
            if self.presets_snapshot().iter().any(|p| p.key == key) {
                return Ok(self.preset_name_prompt(Some(&format!(
                    "Пресет «{name}» уже есть. Введите другое название."
                ))));
            }
            let draft = PresetDraft { name, kind: PresetKind::Both, color: None };
            self.set_draft(Some(draft.clone()));
            return Ok(self.preset_kind_prompt(&draft));
        }
        if step == "preset-kind" {
            let Some(mut draft) = self.pending_draft() else {
                return Ok(self.presets_list_prompt(Some(
                    "Сессия создания пресета устарела. Начните заново.",
                )));
            };
            match value {
                "off" => {
                    draft.kind = PresetKind::Off;
                    return Ok(self.finish_preset(draft, None));
                }
                "color" => {
                    draft.kind = PresetKind::Color;
                    self.set_draft(Some(draft));
                    return Ok(self.preset_color_prompt(None));
                }
                "bright" => {
                    draft.kind = PresetKind::Brightness;
                    self.set_draft(Some(draft));
                    return Ok(self.preset_bright_prompt(None));
                }
                "both" => {
                    draft.kind = PresetKind::Both;
                    self.set_draft(Some(draft));
                    return Ok(self.preset_color_prompt(None));
                }
                _ => {
                    return Ok(self.presets_list_prompt(Some(
                        "Неизвестный вариант пресета. Нажмите «Пресеты» ещё раз.",
                    )));
                }
            }
        }
        if step == "preset-color" {
            let Some(mut draft) = self.pending_draft() else {
                return Ok(self.presets_list_prompt(Some(
                    "Сессия создания пресета устарела. Начните заново.",
                )));
            };
            if value == "custom" {
                self.set_draft(Some(draft.clone()));
                return Ok(self.preset_hex_prompt(&draft, None));
            }
            let Some(rgb) = parse_color_tokens(&norm_tokens(value)) else {
                return Ok(self.preset_color_prompt(Some("Не понял цвет. Выберите цвет из списка.")));
            };
            draft.color = Some(rgb);
            if draft.kind == PresetKind::Both {
                self.set_draft(Some(draft));
                return Ok(self.preset_bright_prompt(None));
            }
            return Ok(self.finish_preset(draft, None));
        }
        if step == "preset-hex" {
            let Some(mut draft) = self.pending_draft() else {
                return Ok(self.presets_list_prompt(Some(
                    "Сессия создания пресета устарела. Начните заново.",
                )));
            };
            let Some(rgb) = parse_color_tokens(&norm_tokens(value)) else {
                self.set_draft(Some(draft.clone()));
                return Ok(self.preset_hex_prompt(
                    &draft,
                    Some("Не понял цвет. Введите #RRGGBB, например #FF6600."),
                ));
            };
            draft.color = Some(rgb);
            if draft.kind == PresetKind::Both {
                self.set_draft(Some(draft));
                return Ok(self.preset_bright_prompt(None));
            }
            return Ok(self.finish_preset(draft, None));
        }
        if step == "preset-bright" {
            let Some(draft) = self.pending_draft() else {
                return Ok(self.presets_list_prompt(Some(
                    "Сессия создания пресета устарела. Начните заново.",
                )));
            };
            let Some(pct) = value
                .trim()
                .trim_end_matches('%')
                .parse::<u8>()
                .ok()
                .filter(|p| *p <= 100)
            else {
                return Ok(self.preset_bright_prompt(Some("Выберите яркость из списка.")));
            };
            return Ok(self.finish_preset(draft, Some(pct)));
        }
        if let Some(idx) = step.strip_prefix("preset-menu-").and_then(|s| s.parse::<usize>().ok()) {
            let presets = self.presets_snapshot();
            let Some(preset) = presets.get(idx).cloned() else {
                return Ok(self.presets_list_prompt(Some(
                    "Пресет не найден — возможно, список изменился.",
                )));
            };
            match value {
                "apply-all" => {
                    let lights = self.snapshot();
                    if lights.is_empty() {
                        return Ok(self.presets_list_prompt(Some(
                            "Список лент пуст. Нажмите «Найти ленты» и добавьте контроллеры.",
                        )));
                    }
                    let req = Request {
                        targets: all_targets(&lights),
                        action: preset_action(&preset),
                    };
                    return self
                        .execute_light(req, format!("Пресет «{}» для всех лент", preset.name))
                        .await;
                }
                "apply-light" => {
                    let lights = self.snapshot();
                    if lights.is_empty() {
                        return Ok(self.presets_list_prompt(Some(
                            "Список лент пуст. Нажмите «Найти ленты» и добавьте контроллеры.",
                        )));
                    }
                    let options = self.light_options(&lights);
                    return Ok(json!({
                        "prompt": {
                            "step": format!("preset-targetlight-{idx}"),
                            "type": "select",
                            "label": cut(&format!("К какой ленте применить пресет «{}»?", preset.name), 120),
                            "options": options
                        }
                    }));
                }
                "rename" => {
                    return Ok(json!({
                        "prompt": {
                            "step": format!("preset-rename-{idx}"),
                            "type": "text",
                            "label": cut(&format!("Новое название для пресета «{}»", preset.name), 120)
                        }
                    }));
                }
                "delete" => {
                    let mut next = presets;
                    next.remove(idx);
                    return match self.store_presets(next) {
                        Ok(()) => Ok(self.presets_list_prompt(Some(&format!(
                            "Пресет «{}» удалён.",
                            preset.name
                        )))),
                        Err(e) => Ok(self.presets_list_prompt(Some(&format!(
                            "Не удалось сохранить пресеты: {e}"
                        )))),
                    };
                }
                _ => return Ok(self.presets_list_prompt(Some("Неизвестное действие с пресетом."))),
            }
        }
        if let Some(idx) = step.strip_prefix("preset-targetlight-").and_then(|s| s.parse::<usize>().ok()) {
            let presets = self.presets_snapshot();
            let lights = self.snapshot();
            let Some(preset) = presets.get(idx).cloned() else {
                return Ok(self.presets_list_prompt(Some("Пресет не найден. Нажмите «Пресеты» ещё раз.")));
            };
            let Some(li) = value.parse::<usize>().ok().filter(|i| *i < lights.len()) else {
                return Ok(self.presets_list_prompt(Some(
                    "Лента не найдена. Нажмите «Пресеты» ещё раз.",
                )));
            };
            let light = &lights[li];
            let req = Request {
                targets: vec![Target { light: li, mask: light.active_mask() }],
                action: preset_action(&preset),
            };
            return self
                .execute_light(req, format!("Пресет «{}» для «{}»", preset.name, light.name))
                .await;
        }
        if let Some(idx) = step.strip_prefix("preset-rename-").and_then(|s| s.parse::<usize>().ok()) {
            let mut presets = self.presets_snapshot();
            let Some(old) = presets.get(idx).map(|p| p.name.clone()) else {
                return Ok(self.presets_list_prompt(Some(
                    "Пресет не найден. Нажмите «Пресеты» ещё раз.",
                )));
            };
            let name = clean_name(value);
            let key = name_key(&name);
            if key.chars().count() < 2 {
                return Ok(self.presets_list_prompt(Some(
                    "Слишком короткое название пресета. Введите хотя бы 2 буквы.",
                )));
            }
            if presets.iter().enumerate().any(|(i, p)| i != idx && p.key == key) {
                return Ok(self.presets_list_prompt(Some(&format!(
                    "Название «{name}» уже занято другим пресетом."
                ))));
            }
            presets[idx].name = name.clone();
            presets[idx].key = key;
            return match self.store_presets(presets) {
                Ok(()) => Ok(self.presets_list_prompt(Some(&format!(
                    "Пресет «{old}» переименован в «{name}»."
                )))),
                Err(e) => Ok(self.presets_list_prompt(Some(&format!(
                    "Не удалось сохранить пресеты: {e}"
                )))),
            };
        }
        Ok(self.presets_list_prompt(Some("Сессия устарела. Нажмите «Пресеты» ещё раз.")))
    }

    async fn command(&self, params: Value) -> Result<Value, String> {
        let text = params.as_str().unwrap_or("");
        let lights = self.snapshot();
        let presets = self.presets_snapshot();
        // Если в фразе есть слово «пресет», не даём обычному разбору превратить её
        // в команду включения/цвета при неизвестном названии пресета.
        let req = if mentions_preset(text) {
            parse_preset_voice(text, &lights, &presets)
        } else {
            parse_voice(text, &lights)
        };
        let Some(req) = req else {
            return Ok(Value::Null);
        };
        let pending = optimistic_reply(&lights, &req);
        match run_wait(self.lights.clone(), req, CMD_WAIT).await {
            Waited::Done(Ok(_)) | Waited::Pending => Ok(json!(pending)),
            Waited::Done(Err(e)) => Ok(json!(format!("Не получилось: {}", cut(&e, 180)))),
        }
    }

    async fn tool(&self, params: Value) -> Result<Value, String> {
        let name = params.get("name").and_then(Value::as_str).unwrap_or("");
        if name != "banlanx_light" {
            return Err("Неизвестный инструмент.".into());
        }
        let args = params.get("arguments").cloned().unwrap_or(Value::Null);
        let lights = self.snapshot();
        let presets = self.presets_snapshot();
        let req = parse_tool(&args, &lights, &presets)?;
        match run_wait(self.lights.clone(), req, TOOL_WAIT).await {
            Waited::Done(Ok(msg)) => Ok(json!(msg)),
            Waited::Done(Err(e)) => Err(cut(&e, 280)),
            Waited::Pending => Err("Лента не успела ответить. Повторите ещё раз.".into()),
        }
    }

    async fn panel_action(&self, params: Value) -> Result<Value, String> {
        let action = params.get("action").and_then(Value::as_str).unwrap_or("");
        let step = params.get("step").and_then(Value::as_str).unwrap_or("");
        let value = params.get("value").and_then(Value::as_str).unwrap_or("");
        if action == "presets" {
            return self.presets_action(step, value).await;
        }
        if action == "list-lights" {
            return self.list_action(step, value).await;
        }
        if action == "scan" && !step.is_empty() {
            if step == "add" {
                return self.scan_add_action(value);
            }
            return self.list_action(step, value).await;
        }
        let message = match action {
            "all-on" | "all-off" => {
                let lights = self.snapshot();
                if lights.is_empty() {
                    "Список лент пуст. Нажмите «Найти ленты».".to_owned()
                } else {
                    let req = Request {
                        targets: all_targets(&lights),
                        action: if action == "all-on" { Action::On } else { Action::Off },
                    };
                    match run_wait(self.lights.clone(), req, ACTION_WAIT).await {
                        Waited::Done(Ok(msg)) => msg,
                        Waited::Done(Err(e)) => format!("Не получилось: {}", cut(&e, 380)),
                        Waited::Pending => "Ленты ещё подключаются. Проверьте через несколько секунд.".into(),
                    }
                }
            }
            "scan" => {
                let lights = self.snapshot();
                match timeout(Duration::from_secs(12), scan_ble(lights.clone())).await {
                    Ok(Ok((msg, found))) => {
                        let known: Vec<String> = found
                            .iter()
                            .filter_map(|item| {
                                lights
                                    .iter()
                                    .find(|l| l.mac.eq_ignore_ascii_case(&item.mac))
                                    .map(|l| format!("{} ({})", l.name, l.mac))
                            })
                            .collect();
                        let candidates: Vec<ScannedLight> = found
                            .into_iter()
                            .filter(|item| {
                                !lights.iter().any(|l| l.mac.eq_ignore_ascii_case(&item.mac))
                            })
                            .collect();
                        if candidates.is_empty() {
                            if known.is_empty() {
                                msg
                            } else {
                                cut(&format!(
                                    "Найдено лент: {}. Все уже есть в списке «Ленты»: {}.",
                                    known.len(),
                                    known.join("; ")
                                ), 480)
                            }
                        } else {
                            let count = candidates.len();
                            let preview: Vec<String> = candidates
                                .iter()
                                .take(4)
                                .map(|item| {
                                    if item.label.trim().is_empty() {
                                        format!("{} ({})", item.mac, model_label(item.model))
                                    } else {
                                        format!(
                                            "{} ({}, {})",
                                            cut(item.label.trim(), 24),
                                            model_label(item.model),
                                            item.mac
                                        )
                                    }
                                })
                                .collect();
                            let options = scan_add_options(&candidates);
                            if let Ok(mut guard) = self.pending_scan.lock() {
                                *guard = candidates;
                            }
                            let mut text = format!(
                                "Найдено новых лент: {}. {} Выберите ленту в списке и нажмите «Продолжить», чтобы добавить её.",
                                count,
                                preview.join("; ")
                            );
                            if !known.is_empty() {
                                text.push_str(&format!(" Уже в списке: {}.", known.join("; ")));
                            }
                            return Ok(json!({
                                "message": cut(&text, 480),
                                "prompt": {
                                    "step": "add",
                                    "type": "select",
                                    "label": "Найденные ленты — выберите, что добавить",
                                    "options": options
                                }
                            }));
                        }
                    }
                    Ok(Err(e)) => format!("Не получилось: {}", cut(&e, 380)),
                    Err(_) => "Поиск занял слишком много времени. Повторите ещё раз.".into(),
                }
            }
            _ => "Неизвестное действие.".into(),
        };
        Ok(json!({ "message": cut(&message, 480) }))
    }

    fn scan_add_action(&self, value: &str) -> Result<Value, String> {
        let pending = self.pending_scan.lock().map(|g| g.clone()).unwrap_or_default();
        if pending.is_empty() {
            return Ok(json!({ "message": "Список найденных устарел. Нажмите «Найти ленты» ещё раз." }));
        }
        if value == "done" {
            if let Ok(mut guard) = self.pending_scan.lock() {
                guard.clear();
            }
            let lights = self.snapshot();
            if lights.is_empty() {
                return Ok(json!({ "message": "Ленты не добавлены. Нажмите «Найти ленты» ещё раз." }));
            }
            return self.list_prompt(&lights, format!(
                "Добавление завершено. Лент в списке: {}. Выберите ленту для управления:",
                lights.len()
            ));
        }
        let Some(idx) = value.parse::<usize>().ok().filter(|i| *i < pending.len()) else {
            return Ok(json!({ "message": "Лента не найдена в списке найденных. Нажмите «Найти ленты» ещё раз." }));
        };
        let item = pending[idx].clone();
        let AddedLight { name: added_name, mac } = self.add_scanned(&item);
        let label = item.label;
        let mut rest = pending;
        rest.remove(idx);
        if let Ok(mut guard) = self.pending_scan.lock() {
            *guard = rest.clone();
        }
        let lights = self.snapshot();
        let channel_hint = if item.model == Model::Sp602e && added_name.is_some() {
            " Для SP602E/CP602E откройте «Ленты» → «Каналы (1–4)…», чтобы назвать нужные каналы и управлять каждым отдельно."
        } else {
            ""
        };
        if rest.is_empty() {
            let name = added_name.unwrap_or(label);
            return self.list_prompt(&lights, format!(
                "Готово: лента «{}» добавлена ({}). Лент в списке: {}.{channel_hint} Выберите ленту для управления:",
                name,
                model_label(item.model),
                lights.len()
            ));
        }
        let options = scan_add_options(&rest);
        let text = match added_name {
            Some(name) => format!(
                "Добавлено: «{}» ({} — {}). Осталось найденных: {}.{channel_hint} Выберите следующую или «Готово».",
                name,
                model_label(item.model),
                mac,
                rest.len()
            ),
            None => format!(
                "Эта лента уже есть в списке. Осталось найденных: {}. Выберите следующую или «Готово».",
                rest.len()
            ),
        };
        Ok(json!({
            "message": cut(&text, 480),
            "prompt": {
                "step": "add",
                "type": "select",
                "label": "Найденные ленты — выберите, что добавить",
                "options": options
            }
        }))
    }

    fn add_scanned(&self, item: &ScannedLight) -> AddedLight {
        let mut lights = self.snapshot();
        if lights.iter().any(|l| l.mac.eq_ignore_ascii_case(&item.mac)) {
            return AddedLight { name: None, mac: item.mac.clone() };
        }
        let name = (1..=99)
            .map(|n| format!("Лента {n}"))
            .find(|cand| !lights.iter().any(|l| l.key == name_key(cand)))
            .unwrap_or_else(|| format!("Лента {}", lights.len() + 1));
        let Some(light) = build_light(&name, item.model, &item.mac) else {
            return AddedLight { name: None, mac: item.mac.clone() };
        };
        let made = light.name.clone();
        lights.push(light);
        if let Err(e) = save_auto_lights(&lights) {
            eprintln!("banlanx-light: не удалось сохранить список лент: {e}");
        }
        if let Ok(mut guard) = self.lights.write() {
            *guard = lights;
        }
        AddedLight { name: Some(made), mac: item.mac.clone() }
    }

    fn light_options(&self, lights: &[Light]) -> Vec<Value> {
        lights
            .iter()
            .enumerate()
            .map(|(i, l)| {
                let model = match l.model {
                    Model::Sp621e => "SP621E",
                    Model::Sp602e => "SP602E/CP602E",
                };
                let tail = &l.mac[l.mac.len().saturating_sub(5)..];
                let channels: Vec<String> = l
                    .channel_names
                    .iter()
                    .enumerate()
                    .filter(|(_, name)| !name.is_empty())
                    .map(|(ci, name)| format!("{} {name}", ci + 1))
                    .collect();
                let label = if l.model == Model::Sp602e {
                    if channels.is_empty() {
                        format!("{} — {}, каналы 1–4, …{}", l.name, model, tail)
                    } else {
                        format!(
                            "{} — {}, каналы: {}, …{}",
                            l.name,
                            model,
                            channels.join(", "),
                            tail
                        )
                    }
                } else {
                    format!("{} — {}, …{}", l.name, model, tail)
                };
                json!({ "value": i.to_string(), "label": cut(&label, 120) })
            })
            .collect()
    }

    fn channels_prompt(&self, idx: usize, light: &Light) -> Value {
        let options: Vec<Value> = (1..=4)
            .map(|channel| {
                let name = light.channel_name(channel);
                let label = if name.is_empty() {
                    format!("Канал {channel} — без названия")
                } else {
                    format!("Канал {channel} — {name}")
                };
                json!({ "value": channel.to_string(), "label": cut(&label, 120) })
            })
            .collect();
        json!({
            "prompt": {
                "step": format!("channels-{idx}"),
                "type": "select",
                "label": cut(&format!("Каналы «{}» — выберите 1–4", light.name), 120),
                "options": options
            }
        })
    }

    fn channel_prompt(&self, idx: usize, light: &Light, channel: usize) -> Value {
        let options: Vec<Value> = [
            ("on", "Включить канал"),
            ("off", "Выключить канал"),
            ("bright", "Яркость канала…"),
            ("color", "Цвет канала…"),
            ("preset", "Применить пресет…"),
            ("rename", "Переименовать канал…"),
            ("clear", "Убрать название канала"),
            ("back", "← К списку каналов"),
        ]
        .iter()
        .map(|(v, l)| json!({ "value": v, "label": l }))
        .collect();
        json!({
            "prompt": {
                "step": format!("channel-{idx}-{channel}"),
                "type": "select",
                "label": cut(&format!("{}: что сделать?", channel_desc(light, channel)), 120),
                "options": options
            }
        })
    }

    fn list_prompt(&self, lights: &[Light], message: String) -> Result<Value, String> {
        let options = self.light_options(lights);
        Ok(json!({
            "message": cut(&message, 480),
            "prompt": {
                "step": "light",
                "type": "select",
                "label": "Ленты",
                "options": options
            }
        }))
    }

    async fn execute_light(&self, req: Request, title: String) -> Result<Value, String> {
        match run_wait(self.lights.clone(), req, ACTION_WAIT).await {
            Waited::Done(Ok(msg)) => Ok(json!({ "message": cut(&format!("{title}: {msg}"), 480) })),
            Waited::Done(Err(e)) => Ok(json!({ "message": cut(&format!("Не получилось: {e}"), 480) })),
            Waited::Pending => Ok(json!({ "message": "Лента ещё выполняет команду. Проверьте через несколько секунд." })),
        }
    }

    async fn list_action(&self, step: &str, value: &str) -> Result<Value, String> {
        let mut lights = self.snapshot();
        if lights.is_empty() {
            return Ok(json!({ "message": "Список лент пуст. Нажмите «Найти ленты» — найденные контроллеры можно будет добавить сюда." }));
        }
        if step.is_empty() {
            return self.list_prompt(&lights, format!(
                "Лент в списке: {}. Выберите ленту, чтобы включить/выключить или настроить:",
                lights.len()
            ));
        }
        if step == "light" {
            let Some(idx) = value.parse::<usize>().ok().filter(|i| *i < lights.len()) else {
                return Ok(json!({ "message": "Лента не найдена. Нажмите «Ленты» ещё раз." }));
            };
            let light = &lights[idx];
            let mut items: Vec<(&str, &str)> = vec![
                ("on", "Включить"),
                ("off", "Выключить"),
                ("bright", "Яркость…"),
                ("color", "Цвет…"),
            ];
            if light.model == Model::Sp602e {
                items.push(("channels", "Каналы (1–4)…"));
            }
            items.extend([
                ("apply-preset", "Применить пресет…"),
                ("rename", "Переименовать…"),
                ("model", "Модель контроллера…"),
                ("delete", "Удалить из списка"),
            ]);
            let options: Vec<Value> = items
                .iter()
                .map(|(v, l)| json!({ "value": v, "label": l }))
                .collect();
            return Ok(json!({
                "prompt": {
                    "step": format!("action-{idx}"),
                    "type": "select",
                    "label": cut(&format!("Что сделать с «{}»?", light.name), 120),
                    "options": options
                }
            }));
        }
        if let Some(idx) = step.strip_prefix("action-").and_then(|s| s.parse::<usize>().ok()) {
            let Some(light) = lights.get(idx).cloned() else {
                return Ok(json!({ "message": "Лента не найдена. Нажмите «Ленты» ещё раз." }));
            };
            match value {
                "on" | "off" => {
                    let on = value == "on";
                    let req = Request {
                        targets: vec![Target { light: idx, mask: light.active_mask() }],
                        action: if on { Action::On } else { Action::Off },
                    };
                    let title = format!("{}: «{}»", if on { "Включаю" } else { "Выключаю" }, light.name);
                    return self.execute_light(req, title).await;
                }
                "bright" => {
                    return Ok(json!({
                        "prompt": {
                            "step": format!("bright-{idx}"),
                            "type": "select",
                            "label": cut(&format!("Яркость для «{}»", light.name), 120),
                            "options": brightness_options()
                        }
                    }));
                }
                "color" => {
                    return Ok(json!({
                        "prompt": {
                            "step": format!("color-{idx}"),
                            "type": "select",
                            "label": cut(&format!("Цвет для «{}»", light.name), 120),
                            "options": color_options()
                        }
                    }));
                }
                "apply-preset" => {
                    let presets = self.presets_snapshot();
                    if presets.is_empty() {
                        return Ok(json!({
                            "message": "Пресетов пока нет. Откройте «Пресеты» и сохраните новый пресет."
                        }));
                    }
                    return Ok(json!({
                        "prompt": {
                            "step": format!("lpreset-{idx}"),
                            "type": "select",
                            "label": cut(&format!("Пресет для «{}»", light.name), 120),
                            "options": preset_options(&presets)
                        }
                    }));
                }
                "channels" => {
                    if light.model != Model::Sp602e {
                        return Ok(json!({ "message": "Каналы 1–4 есть только у SP602E/CP602E. Сначала выберите для этой ленты модель SP602E / CP602E." }));
                    }
                    return Ok(self.channels_prompt(idx, &light));
                }
                "rename" => {
                    return Ok(json!({
                        "prompt": {
                            "step": format!("name-{idx}"),
                            "type": "text",
                            "label": cut(&format!("Новое название для «{}»", light.name), 120)
                        }
                    }));
                }
                "model" => {
                    let options = vec![
                        json!({ "value": "SP621E", "label": "SP621E — команды A0 …" }),
                        json!({ "value": "SP602E", "label": "SP602E / CP602E — команды 88 …, 4 канала" }),
                    ];
                    return Ok(json!({
                        "prompt": {
                            "step": format!("model-{idx}"),
                            "type": "select",
                            "label": cut(&format!("Модель контроллера для «{}»", light.name), 120),
                            "options": options
                        }
                    }));
                }
                "delete" => {
                    let name = light.name.clone();
                    lights.remove(idx);
                    if let Err(e) = save_auto_lights(&lights) {
                        return Ok(json!({ "message": format!("Не удалось сохранить список: {e}") }));
                    }
                    if let Ok(mut guard) = self.lights.write() {
                        *guard = lights;
                    }
                    return Ok(json!({ "message": cut(&format!("Лента «{name}» удалена из списка."), 480) }));
                }
                _ => return Ok(json!({ "message": "Неизвестное действие. Нажмите «Ленты» ещё раз." })),
            }
        }
        if let Some(idx) = step.strip_prefix("channels-").and_then(|s| s.parse::<usize>().ok()) {
            let Some(light) = lights.get(idx).cloned() else {
                return Ok(json!({ "message": "Лента не найдена. Нажмите «Ленты» ещё раз." }));
            };
            if light.model != Model::Sp602e {
                return Ok(json!({ "message": "Каналы 1–4 доступны только для SP602E/CP602E." }));
            }
            if value.is_empty() {
                return Ok(self.channels_prompt(idx, &light));
            }
            let Some(channel) = value.parse::<usize>().ok().filter(|n| (1..=4).contains(n)) else {
                return Ok(json!({ "message": "Канал должен быть числом от 1 до 4." }));
            };
            return Ok(self.channel_prompt(idx, &light, channel));
        }
        if let Some((idx, channel)) = parse_channel_step(step, "channel-") {
            let Some(light) = lights.get(idx).cloned() else {
                return Ok(json!({ "message": "Лента не найдена. Нажмите «Ленты» ещё раз." }));
            };
            if light.model != Model::Sp602e {
                return Ok(json!({ "message": "Каналы 1–4 доступны только для SP602E/CP602E." }));
            }
            let mask = channel_bit(channel);
            match value {
                "on" | "off" => {
                    let on = value == "on";
                    let req = Request {
                        targets: vec![Target { light: idx, mask }],
                        action: if on { Action::On } else { Action::Off },
                    };
                    let title = format!(
                        "{}: {}",
                        if on { "Включаю" } else { "Выключаю" },
                        channel_desc(&light, channel)
                    );
                    return self.execute_light(req, title).await;
                }
                "bright" => {
                    return Ok(json!({
                        "prompt": {
                            "step": format!("chbright-{idx}-{channel}"),
                            "type": "select",
                            "label": cut(&format!("Яркость — {}", channel_desc(&light, channel)), 120),
                            "options": brightness_options()
                        }
                    }));
                }
                "color" => {
                    return Ok(json!({
                        "prompt": {
                            "step": format!("chcolor-{idx}-{channel}"),
                            "type": "select",
                            "label": cut(&format!("Цвет — {}", channel_desc(&light, channel)), 120),
                            "options": color_options()
                        }
                    }));
                }
                "preset" => {
                    let presets = self.presets_snapshot();
                    if presets.is_empty() {
                        return Ok(json!({
                            "message": "Пресетов пока нет. Откройте «Пресеты» и сохраните новый пресет."
                        }));
                    }
                    return Ok(json!({
                        "prompt": {
                            "step": format!("chpreset-{idx}-{channel}"),
                            "type": "select",
                            "label": cut(&format!("Пресет — {}", channel_desc(&light, channel)), 120),
                            "options": preset_options(&presets)
                        }
                    }));
                }
                "rename" => {
                    return Ok(json!({
                        "prompt": {
                            "step": format!("chrename-{idx}-{channel}"),
                            "type": "text",
                            "label": cut(&format!(
                                "Название канала {channel} (например, «Стол»). Сейчас: «{}»",
                                light.channel_name(channel)
                            ), 120)
                        }
                    }));
                }
                "clear" => {
                    let old = light.channel_name(channel).to_owned();
                    if old.is_empty() {
                        return Ok(json!({ "message": format!("У канала {channel} уже нет названия.") }));
                    }
                    lights[idx].channel_names[channel - 1].clear();
                    if let Err(e) = save_auto_lights(&lights) {
                        return Ok(json!({ "message": format!("Не удалось сохранить канал: {e}") }));
                    }
                    if let Ok(mut guard) = self.lights.write() {
                        *guard = lights;
                    }
                    return Ok(json!({ "message": cut(&format!(
                        "Название «{old}» у канала {channel} убрано."
                    ), 480) }));
                }
                "back" => return Ok(self.channels_prompt(idx, &light)),
                _ => return Ok(json!({ "message": "Неизвестное действие с каналом. Нажмите «Ленты» ещё раз." })),
            }
        }
        if let Some((idx, channel)) = parse_channel_step(step, "chbright-") {
            let Some(light) = lights.get(idx).cloned() else {
                return Ok(json!({ "message": "Лента не найдена. Нажмите «Ленты» ещё раз." }));
            };
            if light.model != Model::Sp602e {
                return Ok(json!({ "message": "Каналы 1–4 доступны только для SP602E/CP602E." }));
            }
            let Some(pct) = value.parse::<u8>().ok().filter(|p| *p <= 100) else {
                return Ok(json!({ "message": "Яркость должна быть числом от 0 до 100." }));
            };
            let req = Request {
                targets: vec![Target { light: idx, mask: channel_bit(channel) }],
                action: Action::Brightness(pct),
            };
            return self
                .execute_light(req, format!("Яркость {pct}% — {}", channel_desc(&light, channel)))
                .await;
        }
        if let Some((idx, channel)) = parse_channel_step(step, "chcolor-") {
            let Some(light) = lights.get(idx).cloned() else {
                return Ok(json!({ "message": "Лента не найдена. Нажмите «Ленты» ещё раз." }));
            };
            if light.model != Model::Sp602e {
                return Ok(json!({ "message": "Каналы 1–4 доступны только для SP602E/CP602E." }));
            }
            let Some((r, g, b)) = parse_color_tokens(&norm_tokens(value)) else {
                return Ok(json!({ "message": "Не понял выбранный цвет. Нажмите «Ленты» ещё раз." }));
            };
            let label = MANUAL_COLORS
                .iter()
                .find(|(name, _)| *name == value)
                .map(|(_, label)| *label)
                .unwrap_or(value);
            let req = Request {
                targets: vec![Target { light: idx, mask: channel_bit(channel) }],
                action: Action::Color(r, g, b),
            };
            return self
                .execute_light(req, format!("Цвет «{label}» — {}", channel_desc(&light, channel)))
                .await;
        }
        if let Some((idx, channel)) = parse_channel_step(step, "chrename-") {
            let Some(light) = lights.get(idx).cloned() else {
                return Ok(json!({ "message": "Лента не найдена. Нажмите «Ленты» ещё раз." }));
            };
            if light.model != Model::Sp602e {
                return Ok(json!({ "message": "Каналы 1–4 доступны только для SP602E/CP602E." }));
            }
            let name = clean_name(value);
            let key = name_key(&name);
            if key.chars().count() < 2 {
                return Ok(json!({ "message": "Слишком короткое название канала. Введите хотя бы 2 буквы." }));
            }
            if name_in_use(&lights, &key, Some((idx, Some(channel - 1)))) {
                return Ok(json!({ "message": format!("Название «{name}» уже занято другой лентой или каналом.") }));
            }
            lights[idx].channel_names[channel - 1] = name.clone();
            if let Err(e) = save_auto_lights(&lights) {
                return Ok(json!({ "message": format!("Не удалось сохранить название канала: {e}") }));
            }
            if let Ok(mut guard) = self.lights.write() {
                *guard = lights;
            }
            return Ok(json!({ "message": cut(&format!(
                "Готово: канал {channel} теперь называется «{name}». Теперь можно говорить: «включи {name}» или «выключи {name}»."
            ), 480) }));
        }
        if let Some(idx) = step.strip_prefix("lpreset-").and_then(|s| s.parse::<usize>().ok()) {
            let Some(light) = lights.get(idx).cloned() else {
                return Ok(json!({ "message": "Лента не найдена. Нажмите «Ленты» ещё раз." }));
            };
            let presets = self.presets_snapshot();
            let Some(preset) = value.parse::<usize>().ok().and_then(|pi| presets.get(pi)).cloned() else {
                return Ok(json!({ "message": "Пресет не найден. Нажмите «Ленты» ещё раз." }));
            };
            let req = Request {
                targets: vec![Target { light: idx, mask: light.active_mask() }],
                action: preset_action(&preset),
            };
            return self
                .execute_light(req, format!("Пресет «{}» для «{}»", preset.name, light.name))
                .await;
        }
        if let Some((idx, channel)) = parse_channel_step(step, "chpreset-") {
            let Some(light) = lights.get(idx).cloned() else {
                return Ok(json!({ "message": "Лента не найдена. Нажмите «Ленты» ещё раз." }));
            };
            if light.model != Model::Sp602e {
                return Ok(json!({ "message": "Каналы 1–4 доступны только для SP602E/CP602E." }));
            }
            let presets = self.presets_snapshot();
            let Some(preset) = value.parse::<usize>().ok().and_then(|pi| presets.get(pi)).cloned() else {
                return Ok(json!({ "message": "Пресет не найден. Нажмите «Ленты» ещё раз." }));
            };
            let req = Request {
                targets: vec![Target { light: idx, mask: channel_bit(channel) }],
                action: preset_action(&preset),
            };
            return self
                .execute_light(req, format!("Пресет «{}» — {}", preset.name, channel_desc(&light, channel)))
                .await;
        }
        if let Some(idx) = step.strip_prefix("bright-").and_then(|s| s.parse::<usize>().ok()) {
            let Some(light) = lights.get(idx).cloned() else {
                return Ok(json!({ "message": "Лента не найдена. Нажмите «Ленты» ещё раз." }));
            };
            let Some(pct) = value.parse::<u8>().ok().filter(|p| *p <= 100) else {
                return Ok(json!({ "message": "Яркость должна быть числом от 0 до 100." }));
            };
            let req = Request {
                targets: vec![Target { light: idx, mask: light.active_mask() }],
                action: Action::Brightness(pct),
            };
            return self.execute_light(req, format!("Яркость {pct}% для «{}»", light.name)).await;
        }
        if let Some(idx) = step.strip_prefix("color-").and_then(|s| s.parse::<usize>().ok()) {
            let Some(light) = lights.get(idx).cloned() else {
                return Ok(json!({ "message": "Лента не найдена. Нажмите «Ленты» ещё раз." }));
            };
            let Some((r, g, b)) = parse_color_tokens(&norm_tokens(value)) else {
                return Ok(json!({ "message": "Не понял выбранный цвет. Нажмите «Ленты» ещё раз." }));
            };
            let label = MANUAL_COLORS
                .iter()
                .find(|(name, _)| *name == value)
                .map(|(_, label)| *label)
                .unwrap_or(value);
            let req = Request {
                targets: vec![Target { light: idx, mask: light.active_mask() }],
                action: Action::Color(r, g, b),
            };
            return self.execute_light(req, format!("Цвет «{label}» для «{}»", light.name)).await;
        }
        if let Some(idx) = step.strip_prefix("name-").and_then(|s| s.parse::<usize>().ok()) {
            let Some(light) = lights.get(idx).cloned() else {
                return Ok(json!({ "message": "Лента не найдена. Нажмите «Ленты» ещё раз." }));
            };
            let name = clean_name(value);
            let key = name_key(&name);
            if key.chars().count() < 2 {
                return Ok(json!({ "message": "Слишком короткое название. Введите хотя бы 2 буквы." }));
            }
            if name_in_use(&lights, &key, Some((idx, None))) {
                return Ok(json!({ "message": format!("Название «{name}» уже занято другой лентой или каналом.") }));
            }
            lights[idx].name = name.clone();
            lights[idx].key = key.clone();
            lights[idx].stem = name_stem(&key);
            if let Err(e) = save_auto_lights(&lights) {
                return Ok(json!({ "message": format!("Не удалось сохранить название: {e}") }));
            }
            if let Ok(mut guard) = self.lights.write() {
                *guard = lights;
            }
            return Ok(json!({ "message": cut(&format!("Готово: теперь лента «{}» называется «{name}».", light.name), 480) }));
        }
        if let Some(idx) = step.strip_prefix("model-").and_then(|s| s.parse::<usize>().ok()) {
            let Some(light) = lights.get(idx).cloned() else {
                return Ok(json!({ "message": "Лента не найдена. Нажмите «Ленты» ещё раз." }));
            };
            let model = match value {
                "SP621E" => Model::Sp621e,
                "SP602E" | "CP602E" => Model::Sp602e,
                _ => return Ok(json!({ "message": "Неизвестная модель. Нажмите «Ленты» ещё раз." })),
            };
            lights[idx].model = model;
            if let Err(e) = save_auto_lights(&lights) {
                return Ok(json!({ "message": format!("Не удалось сохранить модель: {e}") }));
            }
            if let Ok(mut guard) = self.lights.write() {
                *guard = lights;
            }
            let label = if model == Model::Sp602e {
                "SP602E / CP602E (команды 88 …, 4 канала). Откройте «Ленты» → «Каналы (1–4)…», чтобы настроить каналы."
            } else {
                "SP621E (команды A0 …)"
            };
            return Ok(json!({ "message": cut(&format!("Готово: для ленты «{}» выбрана модель {label}.", light.name), 480) }));
        }
        Ok(json!({ "message": "Сессия устарела. Нажмите «Ленты» ещё раз." }))
    }

}

fn scan_add_options(pending: &[ScannedLight]) -> Vec<Value> {
    let mut out: Vec<Value> = pending
        .iter()
        .enumerate()
        .map(|(i, item)| {
            let text = if item.label.trim().is_empty() {
                format!("Добавить: {} ({})", item.mac, model_label(item.model))
            } else {
                format!(
                    "Добавить: {} — {} ({})",
                    item.mac,
                    cut(item.label.trim(), 28),
                    model_label(item.model)
                )
            };
            json!({ "value": i.to_string(), "label": cut(&text, 120) })
        })
        .collect();
    out.push(json!({ "value": "done", "label": "Готово — закончить добавление" }));
    out
}

const MANUAL_COLORS: &[(&str, &str)] = &[
    ("красный", "Красный"),
    ("белый", "Белый"),
    ("тёплый", "Тёплый белый"),
    ("оранжевый", "Оранжевый"),
    ("жёлтый", "Жёлтый"),
    ("зелёный", "Зелёный"),
    ("бирюзовый", "Бирюзовый"),
    ("синий", "Синий"),
    ("фиолетовый", "Фиолетовый"),
    ("розовый", "Розовый"),
];

#[tokio::main(flavor = "current_thread")]
async fn main() -> std::io::Result<()> {
    process::serve(|Init { .. }| {
        let lights = load_auto_lights();
        let presets = load_presets();
        eprintln!(
            "banlanx-light: запуск, лент в списке: {}, пресетов: {}",
            lights.len(),
            presets.len()
        );
        Ok(Box::new(Banlanx {
            lights: Arc::new(RwLock::new(lights)),
            pending_scan: Arc::new(Mutex::new(Vec::new())),
            presets: Arc::new(RwLock::new(presets)),
            pending_preset: Arc::new(Mutex::new(None)),
        }) as Box<dyn Plugin>)
    })
    .await
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lights() -> Vec<Light> {
        let settings = json!({
            "lights": [
                {"name": "Стол", "model": "SP621E", "mac": "aa:bb:cc:dd:ee:01"},
                {"name": "кровать", "model": "SP621E", "mac": "AA-BB-CC-DD-EE-02"},
                {"name": "стеллаж", "model": "SP602E", "mac": "aabbccddee03"}
            ]
        });
        parse_lights(settings.as_object().unwrap())
    }

    fn pairs(req: &Request) -> Vec<(usize, u8)> {
        req.targets.iter().map(|t| (t.light, t.mask)).collect()
    }

    fn channelled_lights() -> Vec<Light> {
        let mut l = lights();
        l[0].name = "Гостиная".into();
        l[0].key = "гостиная".into();
        l[0].stem = name_stem("гостиная");
        l[2].channel_names[0] = "Стол".into();
        l[2].channel_names[1] = "Зеркало".into();
        l
    }

    #[test]
    fn settings_parsed() {
        let l = lights();
        assert_eq!(l.len(), 3);
        assert_eq!(l[0].name, "Стол");
        assert_eq!(l[0].key, "стол");
        assert_eq!(l[0].stem, "стол");
        assert_eq!(l[0].mac, "AA:BB:CC:DD:EE:01");
        assert_eq!(l[0].model, Model::Sp621e);
        assert_eq!(l[1].stem, "кроват");
        assert_eq!(l[2].stem, "стеллаж");
        assert_eq!(l[2].model, Model::Sp602e);
        assert_eq!(l[2].mac, "AA:BB:CC:DD:EE:03");
    }

    #[test]
    fn name_stems() {
        assert_eq!(name_stem("стол"), "стол");
        assert_eq!(name_stem("стеллаж"), "стеллаж");
        assert_eq!(name_stem("кровать"), "кроват");
        assert_eq!(name_stem("лампа"), "ламп");
        assert_eq!(name_stem("люстра"), "люстр");
        assert_eq!(name_stem("кресло"), "кресл");
        assert_eq!(name_stem("бра"), "бра");
    }

    #[test]
    fn voice_basic_commands() {
        let l = lights();
        let r = parse_voice("включи стол", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF)], Action::On));

        let r = parse_voice("выключи подсветку кровати", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(1, 0xFF)], Action::Off));

        let r = parse_voice("яркость стеллажа 40", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(2, 0xFF)], Action::Brightness(40)));

        let r = parse_voice("включи стол на 150", &l).unwrap();
        assert_eq!(r.action, Action::Brightness(100));

        let r = parse_voice("включи весь свет", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF), (1, 0xFF), (2, 0xFF)], Action::On));

        let r = parse_voice("выключи всё", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF), (1, 0xFF), (2, 0xFF)], Action::Off));

        let r = parse_voice("включи стол и кровать", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF), (1, 0xFF)], Action::On));
    }

    #[test]
    fn multiword_names_target_one_light_instead_of_all() {
        let mut l = lights();
        for (light, name) in l.iter_mut().zip(["Подсветка стола", "Подсветка стелажа", "Подсветка кровати"]) {
            light.name = name.into();
            light.key = name_key(name);
            light.stem = name_stem(&light.key);
        }
        // Голос: полное название с падежом не должно превращаться в общую «подсветку».
        let r = parse_voice("выключи подсветку кровати", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(2, 0xFF)], Action::Off));
        let r = parse_voice("выключи подсветку стелажа", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(1, 0xFF)], Action::Off));
        // Распознавание речи может написать «стеллажа» с двумя «л».
        let r = parse_voice("выключи подсветку стеллажа", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(1, 0xFF)], Action::Off));
        let r = parse_voice("включи стол", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF)], Action::On));
        let r = parse_voice("сделай подсветку стола синей", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF)], Action::Color(0, 60, 255)));

        // Без явного «всё/весь» общая «подсветка» не перехватывается — её может обрабатывать другой плагин.
        assert!(parse_voice("выключи подсветку", &l).is_none());
        assert!(parse_voice("включи подсветку комнаты", &l).is_none());
        assert!(parse_voice("включи свет в комнате", &l).is_none());
        // А с явным «всё/весь» — действует на все ленты BanlanX.
        let r = parse_voice("выключи всё", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF), (1, 0xFF), (2, 0xFF)], Action::Off));
        let r = parse_voice("выключи весь свет", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF), (1, 0xFF), (2, 0xFF)], Action::Off));
        assert!(parse_tool(&json!({"device": "подсветка комнаты", "action": "off"}), &l, &[]).is_err());

        // Инструмент LLM: полное имя, короткое имя и «все».
        let r = parse_tool(&json!({"device": "Подсветка стола", "action": "off"}), &l, &[]).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF)], Action::Off));
        let r = parse_tool(&json!({"device": "стол", "action": "off"}), &l, &[]).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF)], Action::Off));
        let r = parse_tool(&json!({"device": "Подсветка кровати", "action": "off"}), &l, &[]).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(2, 0xFF)], Action::Off));
        let r = parse_tool(&json!({"device": "все", "action": "off"}), &l, &[]).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF), (1, 0xFF), (2, 0xFF)], Action::Off));
        let r = parse_tool(&json!({"device": "подсветка", "action": "off"}), &l, &[]).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF), (1, 0xFF), (2, 0xFF)], Action::Off));
    }

    #[test]
    fn voice_color_and_step() {
        let l = lights();
        let r = parse_voice("сделай подсветку стола синей", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF)], Action::Color(0, 60, 255)));

        let r = parse_voice("включи кровать теплым", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(1, 0xFF)], Action::Color(255, 170, 90)));

        let r = parse_voice("цвет стеллажа #ff6600", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(2, 0xFF)], Action::Color(255, 102, 0)));

        let r = parse_voice("цвет стола 10 20 30", &l).unwrap();
        assert_eq!(r.action, Action::Color(10, 20, 30));

        let r = parse_voice("погаси стол", &l).unwrap();
        assert_eq!(r.action, Action::Off);

        let r = parse_voice("выключи стол красный", &l).unwrap();
        assert_eq!(r.action, Action::Off);

        let r = parse_voice("стол ярче", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF)], Action::Step(10)));

        let r = parse_voice("сделай кровать темнее", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(1, 0xFF)], Action::Step(-10)));
    }

    #[test]
    fn voice_ignores_foreign_phrases() {
        let l = lights();
        assert!(parse_voice("какой цвет у стола", &l).is_none());
        assert!(parse_voice("включи музыку", &l).is_none());
        assert!(parse_voice("яркость стола", &l).is_none());
        assert!(parse_voice("", &l).is_none());
        assert!(parse_voice("включи стол", &[]).is_none());
        assert!(parse_voice("не включай стол", &l).is_none());
        assert!(parse_voice("выключи стол через 10 минут", &l).is_none());
        assert!(parse_voice("можно включить стол", &l).is_none());
    }

    #[test]
    fn tool_parsing() {
        let l = lights();
        let r = parse_tool(&json!({"device": "стола", "action": "on"}), &l, &[]).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF)], Action::On));

        let r = parse_tool(&json!({"device": "all", "action": "off"}), &l, &[]).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF), (1, 0xFF), (2, 0xFF)], Action::Off));

        let r = parse_tool(&json!({"device": "все", "action": "brightness", "brightness": "50%"}), &l, &[]).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF), (1, 0xFF), (2, 0xFF)], Action::Brightness(50)));

        let r = parse_tool(&json!({"device": "кровать", "action": "brightness", "brightness": 70}), &l, &[]).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(1, 0xFF)], Action::Brightness(70)));

        let r = parse_tool(&json!({"device": "стол", "action": "set_color", "color": "#00ff80"}), &l, &[]).unwrap();
        assert_eq!(r.action, Action::Color(0, 255, 128));

        let r = parse_tool(&json!({"device": "стеллаж", "action": "color", "color": "красный"}), &l, &[]).unwrap();
        assert_eq!(r.action, Action::Color(255, 0, 0));

        let r = parse_tool(&json!({"device": "", "action": "on"}), &l, &[]);
        assert!(r.is_err());
        assert!(parse_tool(&json!({"device": "нет", "action": "on"}), &l, &[]).is_err());
        assert!(parse_tool(&json!({"device": "стол", "action": "toggle"}), &l, &[]).is_err());
        assert!(parse_tool(&json!({"device": "стол", "action": "brightness"}), &l, &[]).is_err());
        assert!(parse_tool(&json!({"device": "стол", "action": "on", "channel": 5}), &l, &[]).is_err());
        let sole = &l[..1];
        let r = parse_tool(&json!({"device": "", "action": "on"}), sole, &[]).unwrap();
        assert_eq!(pairs(&r), vec![(0, 0xFF)]);
    }

    #[test]
    fn exact_frames() {
        let l = lights();
        let (f, _) = frames_for(&l[2], 0xFF, Action::On);
        assert_eq!(f, vec![vec![0x88, 0x82, 0x02, 0xFF, 0x01]]);
        let (f, _) = frames_for(&l[2], 0xFF, Action::Off);
        assert_eq!(f, vec![vec![0x88, 0x82, 0x02, 0xFF, 0x00]]);
        let (f, p) = frames_for(&l[2], 0xFF, Action::Brightness(50));
        assert_eq!(p, Some(50));
        assert_eq!(f, vec![vec![0x88, 0x82, 0x02, 0xFF, 0x01], vec![0x88, 0x85, 0x02, 0xFF, 128]]);
        let (f, _) = frames_for(&l[2], 0xFF, Action::Color(10, 20, 30));
        assert_eq!(
            f,
            vec![
                vec![0x88, 0x82, 0x02, 0xFF, 0x01],
                vec![0x88, 0x83, 0x02, 0xFF, 0x19],
                vec![0x88, 0x89, 0x05, 0xFF, 10, 20, 30, 0xFF]
            ]
        );

        let (f, _) = frames_for(&l[0], 0xFF, Action::On);
        assert_eq!(f, vec![vec![0xA0, 0x62, 0x01, 0x01]]);
        let (f, _) = frames_for(&l[0], 0xFF, Action::Off);
        assert_eq!(f, vec![vec![0xA0, 0x62, 0x01, 0x00]]);
        let (f, _) = frames_for(&l[0], 0xFF, Action::Brightness(100));
        assert_eq!(f, vec![vec![0xA0, 0x62, 0x01, 0x01], vec![0xA0, 0x66, 0x01, 255]]);
        let (f, _) = frames_for(&l[0], 0xFF, Action::Color(10, 20, 30));
        assert_eq!(
            f,
            vec![
                vec![0xA0, 0x62, 0x01, 0x01],
                vec![0xA0, 0x63, 0x01, 0xBE],
                vec![0xA0, 0x69, 0x04, 10, 20, 30, 0xFF]
            ]
        );
    }

    #[test]
    fn sp602e_channel_frames_use_channel_mask() {
        let l = lights();
        for (mask, byte) in [(0x01u8, 0x01u8), (0x02, 0x02), (0x04, 0x04), (0x08, 0x08)] {
            let (f, _) = frames_for(&l[2], mask, Action::On);
            assert_eq!(f, vec![vec![0x88, 0x82, 0x02, byte, 0x01]]);
            let (f, _) = frames_for(&l[2], mask, Action::Off);
            assert_eq!(f, vec![vec![0x88, 0x82, 0x02, byte, 0x00]]);
            let (f, _) = frames_for(&l[2], mask, Action::Brightness(50));
            assert_eq!(f, vec![vec![0x88, 0x82, 0x02, byte, 0x01], vec![0x88, 0x85, 0x02, byte, 128]]);
            let (f, _) = frames_for(&l[2], mask, Action::Color(10, 20, 30));
            assert_eq!(
                f,
                vec![
                    vec![0x88, 0x82, 0x02, byte, 0x01],
                    vec![0x88, 0x83, 0x02, byte, 0x19],
                    vec![0x88, 0x89, 0x05, byte, 10, 20, 30, 0xFF]
                ]
            );
        }
        let (f, _) = frames_for(&l[2], 0x03, Action::On);
        assert_eq!(f, vec![vec![0x88, 0x82, 0x02, 0x03, 0x01]]);
    }

    #[test]
    fn channel_names_map_voice_and_tool_to_exact_channel() {
        let l = channelled_lights();
        assert_eq!(l[2].active_mask(), 0x03);

        let r = parse_voice("включи подсветку стола", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(2, 0x01)], Action::On));

        let r = parse_voice("сделай зеркало синим", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(2, 0x02)], Action::Color(0, 60, 255)));

        let r = parse_voice("выключи стеллаж", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(2, 0x03)], Action::Off));

        let r = parse_voice("включи всё", &l).unwrap();
        assert_eq!(
            (pairs(&r), r.action),
            (vec![(0, 0xFF), (1, 0xFF), (2, 0x03)], Action::On)
        );

        let r = parse_tool(&json!({"device": "стол", "action": "brightness", "brightness": 40}), &l, &[]).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(2, 0x01)], Action::Brightness(40)));

        let r = parse_tool(&json!({"device": "стеллаж", "action": "on", "channel": 4}), &l, &[]).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(2, 0x08)], Action::On));
    }

    #[test]
    fn auto_lights_file_keeps_channels_and_reads_old_format() {
        let old = "AA:BB:CC:DD:EE:01\tSP621E\tЛампа\nAA:BB:CC:DD:EE:03\tSP602E\tСтеллаж\n";
        let parsed = parse_auto_lights(old);
        assert_eq!(parsed.len(), 2);
        assert_eq!(parsed[1].channel_names, empty_channels());

        let mut list = parsed;
        list[1].channel_names[0] = "Стол".into();
        list[1].channel_names[1] = "Зеркало".into();
        let text = auto_lights_text(&list);
        assert!(text.contains("AA:BB:CC:DD:EE:03\tSP602E\tСтеллаж\tСтол\tЗеркало\t\t\n"));
        let restored = parse_auto_lights(&text);
        assert_eq!(restored.len(), 2);
        assert_eq!(restored[1].channel_names[0], "Стол");
        assert_eq!(restored[1].channel_names[1], "Зеркало");
        assert_eq!(restored[1].channel_names[2], "");
        assert_eq!(restored[1].active_mask(), 0x03);
    }

    #[test]
    fn presets_file_roundtrip_and_validation() {
        let list = vec![
            make_preset("Тёплый вечер", true, Some((255, 170, 90)), Some(60)).unwrap(),
            make_preset("Синий", true, Some((0, 60, 255)), None).unwrap(),
            make_preset("Ночь", false, Some((255, 0, 0)), Some(80)).unwrap(),
        ];
        assert_eq!(
            presets_text(&list),
            "Тёплый вечер\ton\tFFAA5A\t60\nСиний\ton\t003CFF\t-\nНочь\toff\t-\t-\n"
        );
        assert_eq!(parse_presets(&presets_text(&list)), list);
        assert_eq!(preset_summary(&list[0]), "Тёплый белый, яркость 60%");
        assert_eq!(preset_summary(&list[1]), "Синий");
        assert_eq!(preset_summary(&list[2]), "Выключить");
        let custom = make_preset("Мой", true, Some((1, 2, 3)), Some(150)).unwrap();
        assert_eq!(custom.brightness, Some(100));
        assert_eq!(preset_summary(&custom), "#010203, яркость 100%");

        let bad = "x\ton\tFFFFFF\t50\nПлохой\ton\tZZZZZZ\t50\nЯрко\ton\tFFFFFF\t150\nДубль\ton\tFF0000\t40\nдубль\toff\t-\t-\nОк\ton\t-\t-\n";
        let parsed = parse_presets(bad);
        assert_eq!(parsed.len(), 2);
        assert_eq!(parsed[0].name, "Дубль");
        assert_eq!(parsed[1].name, "Ок");
    }

    #[test]
    fn preset_state_frames_cover_modes_and_channels() {
        let l = channelled_lights();
        let both = Action::State { on: true, color: Some((1, 2, 3)), brightness: Some(60) };
        let (f, p) = frames_for(&l[2], 0x02, both);
        assert_eq!(p, Some(60));
        assert_eq!(
            f,
            vec![
                vec![0x88, 0x82, 0x02, 0x02, 0x01],
                vec![0x88, 0x83, 0x02, 0x02, 0x19],
                vec![0x88, 0x89, 0x05, 0x02, 1, 2, 3, 0xFF],
                vec![0x88, 0x85, 0x02, 0x02, 153]
            ]
        );
        let (f, p) = frames_for(&l[0], 0xFF, both);
        assert_eq!(p, Some(60));
        assert_eq!(
            f,
            vec![
                vec![0xA0, 0x62, 0x01, 0x01],
                vec![0xA0, 0x63, 0x01, 0xBE],
                vec![0xA0, 0x69, 0x04, 1, 2, 3, 0xFF],
                vec![0xA0, 0x66, 0x01, 153]
            ]
        );

        let color_only = Action::State { on: true, color: Some((10, 20, 30)), brightness: None };
        let (f, p) = frames_for(&l[2], 0x04, color_only);
        assert_eq!(p, None);
        assert_eq!(
            f,
            vec![
                vec![0x88, 0x82, 0x02, 0x04, 0x01],
                vec![0x88, 0x83, 0x02, 0x04, 0x19],
                vec![0x88, 0x89, 0x05, 0x04, 10, 20, 30, 0xFF]
            ]
        );

        let bright_only = Action::State { on: true, color: None, brightness: Some(25) };
        let (f, p) = frames_for(&l[2], 0x01, bright_only);
        assert_eq!(p, Some(25));
        assert_eq!(
            f,
            vec![vec![0x88, 0x82, 0x02, 0x01, 0x01], vec![0x88, 0x85, 0x02, 0x01, 64]]
        );

        let off = Action::State { on: false, color: Some((255, 0, 0)), brightness: Some(50) };
        let (f, p) = frames_for(&l[2], 0x01, off);
        assert_eq!(p, None);
        assert_eq!(f, vec![vec![0x88, 0x82, 0x02, 0x01, 0x00]]);
    }

    #[test]
    fn preset_voice_and_tool_apply_to_all_or_one_light_channel() {
        let l = channelled_lights();
        let presets = vec![
            make_preset("Тёплый вечер", true, Some((255, 170, 90)), Some(60)).unwrap(),
            make_preset("Ночь", false, None, None).unwrap(),
        ];
        let warm = Action::State { on: true, color: Some((255, 170, 90)), brightness: Some(60) };
        let night = Action::State { on: false, color: None, brightness: None };

        let r = parse_preset_voice("примени пресет тёплый вечер", &l, &presets).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF), (1, 0xFF), (2, 0x03)], warm));

        let r = parse_preset_voice("включи пресет ночь на столе", &l, &presets).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(2, 0x01)], night));

        let r = parse_preset_voice("включи пресет тёплый вечер на зеркале", &l, &presets).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(2, 0x02)], warm));

        assert!(parse_preset_voice("включи стол", &l, &presets).is_none());
        assert!(parse_preset_voice("включи пресет неизвестный", &l, &presets).is_none());

        // Название пресета не должно становиться целью, даже если совпадает с именем канала.
        let like_channel = vec![make_preset("Стол", true, Some((255, 0, 0)), Some(50)).unwrap()];
        let r = parse_preset_voice("примени пресет стол", &l, &like_channel).unwrap();
        assert_eq!(
            pairs(&r),
            vec![(0, 0xFF), (1, 0xFF), (2, 0x03)]
        );
        let r = parse_preset_voice("примени пресет стол на зеркале", &l, &like_channel).unwrap();
        assert_eq!(pairs(&r), vec![(2, 0x02)]);

        let r = parse_tool(&json!({"device": "все", "action": "preset", "preset": "Тёплый вечер"}), &l, &presets).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF), (1, 0xFF), (2, 0x03)], warm));

        let r = parse_tool(&json!({"device": "зеркало", "action": "preset", "preset": "ночь"}), &l, &presets).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(2, 0x02)], night));

        let r = parse_tool(&json!({"device": "стеллаж", "action": "preset", "preset": "Тёплый вечер", "channel": 4}), &l, &presets).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(2, 0x08)], warm));

        assert!(parse_tool(&json!({"device": "стол", "action": "preset", "preset": "нет"}), &l, &presets).is_err());
        assert!(parse_tool(&json!({"device": "стол", "action": "preset"}), &l, &presets).is_err());
        assert!(parse_tool(&json!({"device": "стол", "action": "preset", "preset": "ночь"}), &l, &[]).is_err());
    }

    #[tokio::test]
    async fn preset_panel_flow_creates_renames_and_deletes() {
        let dir = std::env::temp_dir().join(format!("banlanx-preset-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let old_dir = std::env::current_dir().unwrap();
        std::env::set_current_dir(&dir).unwrap();

        let plugin = Banlanx {
            lights: Arc::new(RwLock::new(lights())),
            pending_scan: Arc::new(Mutex::new(Vec::new())),
            presets: Arc::new(RwLock::new(Vec::new())),
            pending_preset: Arc::new(Mutex::new(None)),
        };

        let r = plugin.presets_action("", "").await.unwrap();
        assert_eq!(r["prompt"]["step"], "preset-pick");
        assert_eq!(r["prompt"]["options"].as_array().unwrap().len(), 1);

        let r = plugin.presets_action("preset-pick", "new").await.unwrap();
        assert_eq!(r["prompt"]["step"], "preset-newname");
        let r = plugin.presets_action("preset-newname", "Тёплый вечер").await.unwrap();
        assert_eq!(r["prompt"]["step"], "preset-kind");
        let r = plugin.presets_action("preset-kind", "both").await.unwrap();
        assert_eq!(r["prompt"]["step"], "preset-color");
        let r = plugin.presets_action("preset-color", "custom").await.unwrap();
        assert_eq!(r["prompt"]["step"], "preset-hex");
        let r = plugin.presets_action("preset-hex", "#FF6600").await.unwrap();
        assert_eq!(r["prompt"]["step"], "preset-bright");
        let r = plugin.presets_action("preset-bright", "60").await.unwrap();
        assert_eq!(r["prompt"]["step"], "preset-pick");
        assert!(r["message"].as_str().unwrap().contains("сохранён"));
        assert_eq!(plugin.presets_snapshot().len(), 1);
        assert_eq!(
            std::fs::read_to_string("auto_presets.tsv").unwrap(),
            "Тёплый вечер\ton\tFF6600\t60\n"
        );

        let r = plugin.presets_action("preset-pick", "new").await.unwrap();
        assert_eq!(r["prompt"]["step"], "preset-newname");
        let r = plugin.presets_action("preset-newname", "тёплый вечер").await.unwrap();
        assert_eq!(r["prompt"]["step"], "preset-newname");
        assert!(r["message"].as_str().unwrap().contains("уже есть"));

        let r = plugin.presets_action("preset-menu-0", "apply-light").await.unwrap();
        assert_eq!(r["prompt"]["step"], "preset-targetlight-0");
        assert_eq!(r["prompt"]["options"].as_array().unwrap().len(), 3);

        let r = plugin.presets_action("preset-menu-0", "rename").await.unwrap();
        assert_eq!(r["prompt"]["step"], "preset-rename-0");
        let r = plugin.presets_action("preset-rename-0", "Закат").await.unwrap();
        assert!(r["message"].as_str().unwrap().contains("переименован"));
        assert_eq!(plugin.presets_snapshot()[0].name, "Закат");
        assert_eq!(
            std::fs::read_to_string("auto_presets.tsv").unwrap(),
            "Закат\ton\tFF6600\t60\n"
        );

        let r = plugin.presets_action("preset-menu-0", "delete").await.unwrap();
        assert!(r["message"].as_str().unwrap().contains("удалён"));
        assert!(plugin.presets_snapshot().is_empty());
        assert_eq!(std::fs::read_to_string("auto_presets.tsv").unwrap(), "");

        std::env::set_current_dir(&old_dir).unwrap();
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn tool_schema_ready_for_core() {
        let t = tool_def();
        assert_eq!(t["type"], "function");
        assert_eq!(t["name"], "banlanx_light");
        assert!(t["parameters"].is_object());
        assert_eq!(t["parameters"]["required"], json!(["device", "action"]));
        let actions = t["parameters"]["properties"]["action"]["enum"].as_array().unwrap();
        assert!(actions.iter().any(|v| v == "preset"));
        assert!(t["parameters"]["properties"].get("preset").is_some());
    }

    #[test]
    fn brightness_scale() {
        assert_eq!(pct_to_level(0), 0);
        assert_eq!(pct_to_level(50), 128);
        assert_eq!(pct_to_level(100), 255);
        assert_eq!(pct_to_level(200), 255);
    }

    fn scan_objects(devices: &[(&str, &str, &str)]) -> Objects {
        let mut objs = Objects::new();
        for (n, (address, name, alias)) in devices.iter().enumerate() {
            let mut props = Props::new();
            props.insert("Address".into(), OwnedVariant::try_from(Variant::from(*address)).unwrap());
            if !name.is_empty() {
                props.insert("Name".into(), OwnedVariant::try_from(Variant::from(*name)).unwrap());
            }
            if !alias.is_empty() {
                props.insert("Alias".into(), OwnedVariant::try_from(Variant::from(*alias)).unwrap());
            }
            let path = OwnedObjectPath::try_from(format!("/org/bluez/hci0/dev_{n}").as_str()).unwrap();
            objs.insert(path, HashMap::from([(DEVICE.to_owned(), props)]));
        }
        objs
    }

    #[test]
    fn scan_lists_nearby_and_finds_banlanx() {
        let none = scan_message(&scan_objects(&[]), &[]);
        assert!(none.contains("ни одного устройства"), "{none}");

        let nearby = scan_objects(&[("AA:BB:CC:DD:EE:01", "Mi Band", "")]);
        let text = scan_message(&nearby, &[]);
        assert!(text.contains("BanlanX не найдены"), "{text}");
        assert!(text.contains("AA:BB:CC:DD:EE:01"), "{text}");
        assert!(text.contains("Mi Band"), "{text}");

        let found = scan_objects(&[
            ("AA:BB:CC:DD:EE:02", "SP621E-1234", ""),
            ("AA:BB:CC:DD:EE:03", "", "SP602E"),
            ("AA:BB:CC:DD:EE:04", "CP602E", ""),
        ]);
        let text = scan_message(&found, &[]);
        assert!(text.starts_with("Найдено:"), "{text}");
        assert!(text.contains("AA:BB:CC:DD:EE:02 — SP621E-1234"), "{text}");
        assert!(text.contains("AA:BB:CC:DD:EE:03 — SP602E"), "{text}");
        assert!(text.contains("AA:BB:CC:DD:EE:04 — CP602E"), "{text}");
    }

    #[test]
    fn cp602e_uses_sp60xe_protocol() {
        let settings = json!({"lights": [{"name": "стеллаж", "model": "CP602E", "mac": "AA:BB:CC:DD:EE:04"}]});
        let l = parse_lights(settings.as_object().unwrap());
        assert_eq!(l.len(), 1);
        assert_eq!(l[0].model, Model::Sp602e);
        let (f, _) = frames_for(&l[0], 0xFF, Action::On);
        assert_eq!(f, vec![vec![0x88, 0x82, 0x02, 0xFF, 0x01]]);
    }

    #[test]
    fn sp60xe_writes_with_response_first() {
        let both = vec!["write".to_string(), "write-without-response".to_string()];
        assert_eq!(write_modes(&both), ["request", "command"]);
        let command_only = vec!["write-without-response".to_string()];
        assert_eq!(write_modes(&command_only), ["command", "request"]);
        let empty: Vec<String> = Vec::new();
        assert_eq!(write_modes(&empty), ["request", "command"]);
    }

    #[test]
    fn manual_color_options_are_recognized() {
        for (value, _) in MANUAL_COLORS {
            assert!(parse_color_tokens(&norm_tokens(value)).is_some(), "цвет {value} не распознан");
        }
    }

    #[test]
    fn generic_voice_phrases_target_all_lights() {
        let l = lights();
        // Без явного «весь/всё» — не наша цель.
        assert!(parse_voice("сделай подсветку синей", &l).is_none());
        assert!(parse_voice("яркость света 50", &l).is_none());
        let r = parse_voice("сделай весь свет синим", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF), (1, 0xFF), (2, 0xFF)], Action::Color(0, 60, 255)));
        let r = parse_voice("яркость всего света 50", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF), (1, 0xFF), (2, 0xFF)], Action::Brightness(50)));
    }

    #[test]
    fn generated_numbered_names_are_recognized_voice() {
        let settings = json!({"lights": [
            {"name": "Лента 1", "model": "SP621E", "mac": "AA:BB:CC:DD:EE:11"},
            {"name": "Лента 2", "model": "SP602E", "mac": "AA:BB:CC:DD:EE:12"}
        ]});
        let l = parse_lights(settings.as_object().unwrap());
        let r = parse_voice("включи ленту 1", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(0, 0xFF)], Action::On));
        let r = parse_voice("цвет ленты 2 красный", &l).unwrap();
        assert_eq!((pairs(&r), r.action), (vec![(1, 0xFF)], Action::Color(255, 0, 0)));
    }

    #[test]
    fn connection_lost_errors_are_retryable() {
        assert!(is_connection_lost("org.bluez.Error.NotConnected"));
        assert!(is_connection_lost("контроллер неожиданно отключился, повторите команду."));
        assert!(is_connection_lost("сервис управления ffe1 не найден"));
        assert!(!is_connection_lost("org.bluez.Error.NotPermitted"));
    }

    #[test]
    fn model_inference_and_add_options() {
        assert_eq!(infer_model_from_name("CP602E"), Model::Sp602e);
        assert_eq!(infer_model_from_name("SP602E-1234"), Model::Sp602e);
        assert_eq!(infer_model_from_name("SP621E-1234"), Model::Sp621e);
        let opts = scan_add_options(&[
            ScannedLight { mac: "AA:BB:CC:DD:EE:01".into(), label: "SP621E".into(), model: Model::Sp621e },
            ScannedLight { mac: "AA:BB:CC:DD:EE:02".into(), label: "".into(), model: Model::Sp602e },
        ]);
        assert_eq!(opts.len(), 3);
        assert!(opts[0]["label"].as_str().unwrap().starts_with("Добавить:"));
        assert!(opts[1]["label"].as_str().unwrap().contains("SP602E"));
        assert_eq!(opts[2]["value"], "done");
    }
}
