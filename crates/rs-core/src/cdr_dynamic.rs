//! Dynamic ROS 2 `.msg` / MCAP `ros2msg` Schema Parser & OMG CDR Runtime Reflection.
//!
//! Supports arbitrary multi-section ROS 2 `.msg` schemas (separated by `===...` + `MSG: pkg/Type`),
//! all ROS 2 primitives, bounded/unbounded strings, `wstring`, fixed arrays (`T[N]`), dynamic
//! sequences (`T[]`), bounded sequences (`T[<=N]`), constants (skipped on wire), default values,
//! comments, built-in `builtin_interfaces/Time` & `std_msgs/Header`, and arbitrarily nested
//! custom message types with exact OMG CDR 1/2/4/8-byte alignment relative to payload start.

use std::collections::HashMap;

use serde::{Deserialize, Serialize};
use serde_json::{Map, Number, Value};

use crate::cdr::{CdrReader, CdrWriter, Endian};

const MAX_RECURSION_DEPTH: usize = 32;
const MAX_DYNAMIC_SEQ_LEN: usize = 1_000_000;
const MAX_ARRAY_SERIES_ELEMS: usize = 32;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PrimitiveType {
    Bool,
    Byte,
    Char,
    Int8,
    Uint8,
    Int16,
    Uint16,
    Int32,
    Uint32,
    Int64,
    Uint64,
    Float32,
    Float64,
    String,
    WString,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum FieldType {
    Primitive(PrimitiveType),
    Custom(String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FieldCardinality {
    Single,
    FixedArray(usize),
    DynamicSequence,
    BoundedSequence(usize),
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FieldDef {
    pub name: String,
    pub field_type: FieldType,
    pub cardinality: FieldCardinality,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct MessageDef {
    pub name: String,
    pub package: Option<String>,
    pub fields: Vec<FieldDef>,
}

/// Registry of parsed ROS 2 message definitions keyed by canonical type name (`pkg/msg/Type`).
#[derive(Debug, Clone, Default)]
pub struct SchemaRegistry {
    messages: HashMap<String, MessageDef>,
}

impl SchemaRegistry {
    pub fn new_with_builtins() -> Self {
        let mut reg = Self {
            messages: HashMap::new(),
        };
        reg.register_builtins();
        reg
    }

    fn register_builtins(&mut self) {
        self.insert_builtin(
            "builtin_interfaces/msg/Time",
            vec![
                FieldDef {
                    name: "sec".to_string(),
                    field_type: FieldType::Primitive(PrimitiveType::Int32),
                    cardinality: FieldCardinality::Single,
                },
                FieldDef {
                    name: "nanosec".to_string(),
                    field_type: FieldType::Primitive(PrimitiveType::Uint32),
                    cardinality: FieldCardinality::Single,
                },
            ],
        );
        self.insert_builtin(
            "builtin_interfaces/msg/Duration",
            vec![
                FieldDef {
                    name: "sec".to_string(),
                    field_type: FieldType::Primitive(PrimitiveType::Int32),
                    cardinality: FieldCardinality::Single,
                },
                FieldDef {
                    name: "nanosec".to_string(),
                    field_type: FieldType::Primitive(PrimitiveType::Uint32),
                    cardinality: FieldCardinality::Single,
                },
            ],
        );
        self.insert_builtin(
            "std_msgs/msg/Header",
            vec![
                FieldDef {
                    name: "stamp".to_string(),
                    field_type: FieldType::Custom("builtin_interfaces/msg/Time".to_string()),
                    cardinality: FieldCardinality::Single,
                },
                FieldDef {
                    name: "frame_id".to_string(),
                    field_type: FieldType::Primitive(PrimitiveType::String),
                    cardinality: FieldCardinality::Single,
                },
            ],
        );
        // Common geometry_msgs builtins as convenient fallbacks when omitted from compact schemas
        let vec3_fields = vec![
            FieldDef {
                name: "x".to_string(),
                field_type: FieldType::Primitive(PrimitiveType::Float64),
                cardinality: FieldCardinality::Single,
            },
            FieldDef {
                name: "y".to_string(),
                field_type: FieldType::Primitive(PrimitiveType::Float64),
                cardinality: FieldCardinality::Single,
            },
            FieldDef {
                name: "z".to_string(),
                field_type: FieldType::Primitive(PrimitiveType::Float64),
                cardinality: FieldCardinality::Single,
            },
        ];
        self.insert_builtin("geometry_msgs/msg/Vector3", vec3_fields.clone());
        self.insert_builtin("geometry_msgs/msg/Point", vec3_fields);
        self.insert_builtin(
            "geometry_msgs/msg/Quaternion",
            vec![
                FieldDef {
                    name: "x".to_string(),
                    field_type: FieldType::Primitive(PrimitiveType::Float64),
                    cardinality: FieldCardinality::Single,
                },
                FieldDef {
                    name: "y".to_string(),
                    field_type: FieldType::Primitive(PrimitiveType::Float64),
                    cardinality: FieldCardinality::Single,
                },
                FieldDef {
                    name: "z".to_string(),
                    field_type: FieldType::Primitive(PrimitiveType::Float64),
                    cardinality: FieldCardinality::Single,
                },
                FieldDef {
                    name: "w".to_string(),
                    field_type: FieldType::Primitive(PrimitiveType::Float64),
                    cardinality: FieldCardinality::Single,
                },
            ],
        );
    }

    fn insert_builtin(&mut self, canonical: &str, fields: Vec<FieldDef>) {
        let pkg = extract_package(canonical);
        self.messages.insert(
            canonical.to_string(),
            MessageDef {
                name: canonical.to_string(),
                package: pkg,
                fields,
            },
        );
    }

    pub fn insert(&mut self, def: MessageDef) {
        self.messages.insert(def.name.clone(), def);
    }

    pub fn get(&self, type_name: &str) -> Option<&MessageDef> {
        self.resolve(type_name, None)
    }

    pub fn type_names(&self) -> Vec<String> {
        let mut names: Vec<String> = self.messages.keys().cloned().collect();
        names.sort();
        names
    }

    pub fn resolve(&self, type_name: &str, current_pkg: Option<&str>) -> Option<&MessageDef> {
        let trimmed = type_name.trim();
        let canonical = canonicalize_type_name(trimmed);
        if let Some(def) = self.messages.get(&canonical) {
            return Some(def);
        }
        if !trimmed.contains('/') {
            if let Some(pkg) = current_pkg {
                let qualified = format!("{pkg}/msg/{trimmed}");
                if let Some(def) = self.messages.get(&qualified) {
                    return Some(def);
                }
            }
            if let Some(def) = self.messages.get(trimmed) {
                return Some(def);
            }
            // Unique suffix fallback for unqualified local type references
            let suffix = format!("/{trimmed}");
            let mut matched: Option<&MessageDef> = None;
            for (k, v) in &self.messages {
                if k.ends_with(&suffix) {
                    if matched.is_some() {
                        return None;
                    }
                    matched = Some(v);
                }
            }
            return matched;
        }
        None
    }
}

/// Normalizes ROS 2 type names (`pkg/Type` -> `pkg/msg/Type`, `Header` -> `std_msgs/msg/Header`).
pub fn canonicalize_type_name(raw: &str) -> String {
    let t = raw.trim().trim_start_matches('/');
    match t {
        "Header" | "std_msgs/Header" | "std_msgs/msg/Header" => {
            return "std_msgs/msg/Header".to_string();
        }
        "Time" | "time" | "builtin_interfaces/Time" | "builtin_interfaces/msg/Time" => {
            return "builtin_interfaces/msg/Time".to_string();
        }
        "Duration"
        | "duration"
        | "builtin_interfaces/Duration"
        | "builtin_interfaces/msg/Duration" => {
            return "builtin_interfaces/msg/Duration".to_string();
        }
        _ => {}
    }
    let parts: Vec<&str> = t.split('/').filter(|s| !s.is_empty()).collect();
    match parts.as_slice() {
        [pkg, ty] => format!("{pkg}/msg/{ty}"),
        [pkg, ns, ty] => format!("{pkg}/{ns}/{ty}"),
        _ => t.to_string(),
    }
}

fn extract_package(canonical: &str) -> Option<String> {
    canonical.split('/').next().and_then(|first| {
        if canonical.contains('/') && !first.is_empty() {
            Some(first.to_string())
        } else {
            None
        }
    })
}

fn strip_comment(line: &str) -> &str {
    let mut in_single = false;
    let mut in_double = false;
    let mut escaped = false;
    for (idx, ch) in line.char_indices() {
        if escaped {
            escaped = false;
            continue;
        }
        if ch == '\\' && (in_single || in_double) {
            escaped = true;
            continue;
        }
        if ch == '\'' && !in_double {
            in_single = !in_single;
        } else if ch == '"' && !in_single {
            in_double = !in_double;
        } else if ch == '#' && !in_single && !in_double {
            return &line[..idx];
        }
    }
    line
}

fn is_section_separator(line: &str) -> bool {
    let t = line.trim();
    t.len() >= 3 && t.bytes().all(|b| b == b'=')
}

fn parse_primitive(base: &str) -> Option<PrimitiveType> {
    match base {
        "bool" => Some(PrimitiveType::Bool),
        "byte" | "octet" => Some(PrimitiveType::Byte),
        "char" => Some(PrimitiveType::Char),
        "int8" => Some(PrimitiveType::Int8),
        "uint8" => Some(PrimitiveType::Uint8),
        "int16" => Some(PrimitiveType::Int16),
        "uint16" => Some(PrimitiveType::Uint16),
        "int32" => Some(PrimitiveType::Int32),
        "uint32" => Some(PrimitiveType::Uint32),
        "int64" => Some(PrimitiveType::Int64),
        "uint64" => Some(PrimitiveType::Uint64),
        "float32" => Some(PrimitiveType::Float32),
        "float64" => Some(PrimitiveType::Float64),
        "string" => Some(PrimitiveType::String),
        "wstring" => Some(PrimitiveType::WString),
        _ => None,
    }
}

fn parse_type_spec(raw: &str, current_pkg: Option<&str>) -> Result<(FieldType, FieldCardinality), String> {
    let s = raw.trim();
    let (base_part, cardinality) = if let Some(open) = s.find('[') {
        if !s.ends_with(']') {
            return Err(format!("malformed array syntax in type '{s}'"));
        }
        let inner = s[open + 1..s.len() - 1].trim();
        let card = if inner.is_empty() {
            FieldCardinality::DynamicSequence
        } else if let Some(bound_str) = inner.strip_prefix("<=") {
            let n = bound_str
                .trim()
                .parse::<usize>()
                .map_err(|_| format!("invalid bounded sequence length in '{s}'"))?;
            FieldCardinality::BoundedSequence(n)
        } else {
            let n = inner
                .parse::<usize>()
                .map_err(|_| format!("invalid fixed array length in '{s}'"))?;
            FieldCardinality::FixedArray(n)
        };
        (&s[..open], card)
    } else {
        (s, FieldCardinality::Single)
    };

    // Strip bounded string suffix (`string<=64`, `wstring<=32`)
    let clean_base = if let Some(idx) = base_part.find("<=") {
        base_part[..idx].trim()
    } else {
        base_part.trim()
    };

    if clean_base.is_empty() {
        return Err(format!("empty base type in '{raw}'"));
    }

    if let Some(prim) = parse_primitive(clean_base) {
        return Ok((FieldType::Primitive(prim), cardinality));
    }

    let resolved = if !clean_base.contains('/')
        && !matches!(clean_base, "Header" | "Time" | "time" | "Duration" | "duration")
    {
        if let Some(pkg) = current_pkg {
            format!("{pkg}/msg/{clean_base}")
        } else {
            clean_base.to_string()
        }
    } else {
        canonicalize_type_name(clean_base)
    };
    Ok((FieldType::Custom(resolved), cardinality))
}

/// Parses a single- or multi-section ROS 2 `.msg` / MCAP `ros2msg` schema into a [`SchemaRegistry`].
pub fn parse_ros2_msg_schema(root_type: &str, schema_text: &str) -> Result<SchemaRegistry, String> {
    let root_canon = canonicalize_type_name(root_type);
    if root_canon.is_empty() {
        return Err("root_type must not be empty".to_string());
    }

    let mut registry = SchemaRegistry::new_with_builtins();
    let mut current_name = root_canon.clone();
    let mut current_pkg = extract_package(&current_name);
    let mut current_fields: Vec<FieldDef> = Vec::new();
    let mut has_section_content = false;

    let flush_section = |registry: &mut SchemaRegistry,
                         name: &str,
                         pkg: Option<String>,
                         fields: &mut Vec<FieldDef>| {
        if !name.is_empty() {
            registry.insert(MessageDef {
                name: name.to_string(),
                package: pkg,
                fields: std::mem::take(fields),
            });
        }
    };

    for raw_line in schema_text.lines() {
        if is_section_separator(raw_line) {
            if has_section_content || !current_fields.is_empty() {
                flush_section(
                    &mut registry,
                    &current_name,
                    current_pkg.clone(),
                    &mut current_fields,
                );
            }
            current_name.clear();
            current_pkg = None;
            has_section_content = false;
            continue;
        }

        let clean = strip_comment(raw_line).trim();
        if clean.is_empty() {
            continue;
        }

        if let Some(rest) = clean.strip_prefix("MSG:") {
            let section_type = canonicalize_type_name(rest.trim());
            if section_type.is_empty() {
                return Err("empty MSG: header in ROS 2 schema".to_string());
            }
            current_name = section_type;
            current_pkg = extract_package(&current_name);
            has_section_content = true;
            continue;
        }

        if current_name.is_empty() {
            current_name = root_canon.clone();
            current_pkg = extract_package(&current_name);
        }
        has_section_content = true;

        // Split `<type_spec> <name_and_rest>`
        let mut parts = clean.splitn(2, char::is_whitespace);
        let type_token = parts.next().unwrap_or("").trim();
        let rest = parts.next().unwrap_or("").trim();
        if type_token.is_empty() || rest.is_empty() {
            return Err(format!("invalid ROS 2 field declaration: '{clean}'"));
        }

        // Detect constant (`TYPE NAME=VALUE` or `TYPE NAME = VALUE`) and ignore on wire
        let name_end = rest
            .find(|c: char| c.is_whitespace() || c == '=')
            .unwrap_or(rest.len());
        let field_name = &rest[..name_end];
        let after_name = rest[name_end..].trim_start();
        if after_name.starts_with('=') {
            // Constant definition — ignored during CDR binary field decode/encode
            continue;
        }
        if field_name.is_empty() {
            return Err(format!("missing field name in declaration: '{clean}'"));
        }

        let (field_type, cardinality) = parse_type_spec(type_token, current_pkg.as_deref())?;
        current_fields.push(FieldDef {
            name: field_name.to_string(),
            field_type,
            cardinality,
        });
    }

    if has_section_content || !current_fields.is_empty() || registry.get(&root_canon).is_none() {
        if current_name.is_empty() {
            current_name = root_canon.clone();
            current_pkg = extract_package(&current_name);
        }
        flush_section(&mut registry, &current_name, current_pkg, &mut current_fields);
    }

    if registry.get(&root_canon).is_none() {
        return Err(format!("root type '{root_type}' not defined in schema"));
    }
    Ok(registry)
}

fn decode_primitive(r: &mut CdrReader<'_>, prim: PrimitiveType) -> Result<Value, String> {
    Ok(match prim {
        PrimitiveType::Bool => Value::Bool(r.read_bool()?),
        PrimitiveType::Byte | PrimitiveType::Char | PrimitiveType::Uint8 => {
            Value::from(r.read_u8()?)
        }
        PrimitiveType::Int8 => Value::from(r.read_i8()?),
        PrimitiveType::Int16 => Value::from(r.read_i16()?),
        PrimitiveType::Uint16 => Value::from(r.read_u16()?),
        PrimitiveType::Int32 => Value::from(r.read_i32()?),
        PrimitiveType::Uint32 => Value::from(r.read_u32()?),
        PrimitiveType::Int64 => Value::from(r.read_i64()?),
        PrimitiveType::Uint64 => Value::from(r.read_u64()?),
        PrimitiveType::Float32 => {
            let v = r.read_f32()? as f64;
            Number::from_f64(v).map(Value::Number).unwrap_or(Value::Null)
        }
        PrimitiveType::Float64 => {
            let v = r.read_f64()?;
            Number::from_f64(v).map(Value::Number).unwrap_or(Value::Null)
        }
        PrimitiveType::String => Value::String(r.read_string()?),
        PrimitiveType::WString => Value::String(r.read_wstring()?),
    })
}

fn decode_message_recursive(
    registry: &SchemaRegistry,
    type_name: &str,
    current_pkg: Option<&str>,
    r: &mut CdrReader<'_>,
    depth: usize,
) -> Result<Value, String> {
    if depth > MAX_RECURSION_DEPTH {
        return Err(format!(
            "CDR reflection recursion depth exceeded at '{type_name}'"
        ));
    }
    let def = registry
        .resolve(type_name, current_pkg)
        .ok_or_else(|| format!("unknown ROS 2 message type '{type_name}'"))?;
    let pkg = def.package.as_deref();
    let mut obj = Map::with_capacity(def.fields.len());

    for field in &def.fields {
        let val = match field.cardinality {
            FieldCardinality::Single => match &field.field_type {
                FieldType::Primitive(p) => decode_primitive(r, *p)?,
                FieldType::Custom(sub) => {
                    decode_message_recursive(registry, sub, pkg, r, depth + 1)?
                }
            },
            FieldCardinality::FixedArray(n) => {
                if n > MAX_DYNAMIC_SEQ_LEN {
                    return Err(format!(
                        "fixed array length {n} exceeds limit on '{}'",
                        field.name
                    ));
                }
                let mut arr = Vec::with_capacity(n);
                for _ in 0..n {
                    arr.push(match &field.field_type {
                        FieldType::Primitive(p) => decode_primitive(r, *p)?,
                        FieldType::Custom(sub) => {
                            decode_message_recursive(registry, sub, pkg, r, depth + 1)?
                        }
                    });
                }
                Value::Array(arr)
            }
            FieldCardinality::DynamicSequence | FieldCardinality::BoundedSequence(_) => {
                let count = r.read_u32()? as usize;
                if count > MAX_DYNAMIC_SEQ_LEN {
                    return Err(format!(
                        "CDR sequence length {count} exceeds limit on '{}'",
                        field.name
                    ));
                }
                if let FieldCardinality::BoundedSequence(max_n) = field.cardinality {
                    if count > max_n {
                        return Err(format!(
                            "CDR bounded sequence length {count} exceeds bound {max_n} on '{}'",
                            field.name
                        ));
                    }
                }
                let mut arr = Vec::with_capacity(count.min(4096));
                for _ in 0..count {
                    arr.push(match &field.field_type {
                        FieldType::Primitive(p) => decode_primitive(r, *p)?,
                        FieldType::Custom(sub) => {
                            decode_message_recursive(registry, sub, pkg, r, depth + 1)?
                        }
                    });
                }
                Value::Array(arr)
            }
        };
        obj.insert(field.name.clone(), val);
    }

    Ok(Value::Object(obj))
}

/// Decodes arbitrary OMG CDR bytes (LE or BE encapsulation header) into JSON using `registry`.
pub fn decode_cdr_dynamic(
    registry: &SchemaRegistry,
    root_type: &str,
    cdr_bytes: &[u8],
) -> Result<Value, String> {
    let mut reader = CdrReader::new(cdr_bytes)?;
    decode_message_recursive(registry, root_type, None, &mut reader, 0)
}

fn encode_primitive(w: &mut CdrWriter, prim: PrimitiveType, val: Option<&Value>) -> Result<(), String> {
    match prim {
        PrimitiveType::Bool => {
            let b = val
                .and_then(|v| v.as_bool().or_else(|| v.as_i64().map(|n| n != 0)))
                .unwrap_or(false);
            w.write_bool(b);
        }
        PrimitiveType::Byte | PrimitiveType::Char | PrimitiveType::Uint8 => {
            let n = val
                .and_then(|v| {
                    v.as_u64()
                        .or_else(|| v.as_i64().map(|i| i as u64))
                        .or_else(|| v.as_str().and_then(|s| s.bytes().next().map(u64::from)))
                })
                .unwrap_or(0) as u8;
            w.write_u8(n);
        }
        PrimitiveType::Int8 => {
            let n = val.and_then(Value::as_i64).unwrap_or(0) as i8;
            w.write_i8(n);
        }
        PrimitiveType::Int16 => {
            let n = val.and_then(Value::as_i64).unwrap_or(0) as i16;
            w.write_i16(n);
        }
        PrimitiveType::Uint16 => {
            let n = val
                .and_then(|v| v.as_u64().or_else(|| v.as_i64().map(|i| i as u64)))
                .unwrap_or(0) as u16;
            w.write_u16(n);
        }
        PrimitiveType::Int32 => {
            let n = val.and_then(Value::as_i64).unwrap_or(0) as i32;
            w.write_i32(n);
        }
        PrimitiveType::Uint32 => {
            let n = val
                .and_then(|v| v.as_u64().or_else(|| v.as_i64().map(|i| i as u64)))
                .unwrap_or(0) as u32;
            w.write_u32(n);
        }
        PrimitiveType::Int64 => {
            let n = val.and_then(Value::as_i64).unwrap_or(0);
            w.write_i64(n);
        }
        PrimitiveType::Uint64 => {
            let n = val
                .and_then(|v| v.as_u64().or_else(|| v.as_i64().map(|i| i as u64)))
                .unwrap_or(0);
            w.write_u64(n);
        }
        PrimitiveType::Float32 => {
            let f = val.and_then(Value::as_f64).unwrap_or(0.0) as f32;
            w.write_f32(f);
        }
        PrimitiveType::Float64 => {
            let f = val.and_then(Value::as_f64).unwrap_or(0.0);
            w.write_f64(f);
        }
        PrimitiveType::String => {
            let s = val.and_then(Value::as_str).unwrap_or("");
            w.write_string(s);
        }
        PrimitiveType::WString => {
            let s = val.and_then(Value::as_str).unwrap_or("");
            w.write_wstring(s);
        }
    }
    Ok(())
}

fn encode_message_recursive(
    registry: &SchemaRegistry,
    type_name: &str,
    current_pkg: Option<&str>,
    val: &Value,
    w: &mut CdrWriter,
    depth: usize,
) -> Result<(), String> {
    if depth > MAX_RECURSION_DEPTH {
        return Err(format!(
            "CDR encode recursion depth exceeded at '{type_name}'"
        ));
    }
    let def = registry
        .resolve(type_name, current_pkg)
        .ok_or_else(|| format!("unknown ROS 2 message type '{type_name}'"))?;
    let pkg = def.package.as_deref();
    let obj = val.as_object();
    let empty_obj = Value::Object(Map::new());

    for field in &def.fields {
        let fval = obj.and_then(|m| m.get(&field.name));
        match field.cardinality {
            FieldCardinality::Single => match &field.field_type {
                FieldType::Primitive(p) => encode_primitive(w, *p, fval)?,
                FieldType::Custom(sub) => {
                    encode_message_recursive(
                        registry,
                        sub,
                        pkg,
                        fval.unwrap_or(&empty_obj),
                        w,
                        depth + 1,
                    )?;
                }
            },
            FieldCardinality::FixedArray(n) => {
                let items = fval.and_then(Value::as_array);
                for i in 0..n {
                    let elem = items.and_then(|a| a.get(i));
                    match &field.field_type {
                        FieldType::Primitive(p) => encode_primitive(w, *p, elem)?,
                        FieldType::Custom(sub) => {
                            encode_message_recursive(
                                registry,
                                sub,
                                pkg,
                                elem.unwrap_or(&empty_obj),
                                w,
                                depth + 1,
                            )?;
                        }
                    }
                }
            }
            FieldCardinality::DynamicSequence | FieldCardinality::BoundedSequence(_) => {
                let items = fval.and_then(Value::as_array).map(Vec::as_slice).unwrap_or(&[]);
                if let FieldCardinality::BoundedSequence(max_n) = field.cardinality {
                    if items.len() > max_n {
                        return Err(format!(
                            "sequence length {} exceeds bound {max_n} on '{}'",
                            items.len(),
                            field.name
                        ));
                    }
                }
                w.write_u32(items.len() as u32);
                for elem in items {
                    match &field.field_type {
                        FieldType::Primitive(p) => encode_primitive(w, *p, Some(elem))?,
                        FieldType::Custom(sub) => {
                            encode_message_recursive(registry, sub, pkg, elem, w, depth + 1)?;
                        }
                    }
                }
            }
        }
    }
    Ok(())
}

/// Encodes JSON into OMG CDR Little-Endian bytes (`00 01 00 00` + aligned payload).
pub fn encode_cdr_dynamic(
    registry: &SchemaRegistry,
    root_type: &str,
    val: &Value,
) -> Result<Vec<u8>, String> {
    encode_cdr_dynamic_with_endian(registry, root_type, val, Endian::Little)
}

/// Encodes JSON into OMG CDR bytes with explicit endianness (`Little` or `Big`).
pub fn encode_cdr_dynamic_with_endian(
    registry: &SchemaRegistry,
    root_type: &str,
    val: &Value,
    endian: Endian,
) -> Result<Vec<u8>, String> {
    let mut writer = match endian {
        Endian::Little => CdrWriter::new_le(),
        Endian::Big => CdrWriter::new_be(),
    };
    encode_message_recursive(registry, root_type, None, val, &mut writer, 0)?;
    Ok(writer.finish())
}

/// Flattens nested numeric fields from a decoded JSON value into `(path, f64)` series entries
/// (e.g. `imu.accel.x -> 0.12`, `temps[0] -> 41.5`).
pub fn extract_numeric_series(prefix: &str, val: &Value) -> Vec<(String, f64)> {
    let mut out = Vec::new();
    collect_numeric_series(prefix, val, &mut out);
    out
}

fn collect_numeric_series(prefix: &str, val: &Value, out: &mut Vec<(String, f64)>) {
    match val {
        Value::Number(n) => {
            if let Some(f) = n.as_f64() {
                if f.is_finite() && !prefix.is_empty() {
                    out.push((prefix.to_string(), f));
                }
            }
        }
        Value::Object(map) => {
            let mut keys: Vec<&String> = map.keys().collect();
            keys.sort();
            for k in keys {
                let next = if prefix.is_empty() {
                    k.clone()
                } else {
                    format!("{prefix}.{k}")
                };
                if let Some(child) = map.get(k) {
                    collect_numeric_series(&next, child, out);
                }
            }
        }
        Value::Array(arr) => {
            for (idx, item) in arr.iter().take(MAX_ARRAY_SERIES_ELEMS).enumerate() {
                let next = format!("{prefix}[{idx}]");
                collect_numeric_series(&next, item, out);
            }
        }
        Value::Bool(_) | Value::String(_) | Value::Null => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cdr::{CDR_ENCAP_BE, CDR_ENCAP_LE};
    use serde_json::json;

    const NESTED_SCHEMA: &str = r#"
# Custom multi-section ROS 2 message with constants, defaults, alignment & nested types
int32 MODE_IDLE = 0
uint8 MODE_ACTIVE=1
std_msgs/Header header
bool armed false
uint8 mode 1
int16 raw_adc -1234
float64 timestamp_s 0.0
string<=64 tag "default_tag"
wstring wide_label
float32[3] accel
uint16[] cell_mv
int64[<=4] ticks
SensorSample primary
SensorSample[] aux_samples
================================================================================
MSG: robostudio_msgs/SensorSample
byte status
float64 value
string unit
"#;

    #[test]
    fn parses_multi_section_schema_and_roundtrips_le_and_be_with_alignment() {
        let reg = parse_ros2_msg_schema("robostudio_msgs/msg/DiagPacket", NESTED_SCHEMA)
            .expect("parse schema");

        let sample = json!({
            "header": {
                "stamp": { "sec": 1700001234, "nanosec": 567890123 },
                "frame_id": "imu_link"
            },
            "armed": true,
            "mode": 2,
            "raw_adc": -1024,
            "timestamp_s": 42.125,
            "tag": "rover-alpha",
            "wide_label": "IMU-Ω",
            "accel": [0.125, -0.25, 9.8125],
            "cell_mv": [3710, 3725, 3718, 3720],
            "ticks": [-100000000000i64, 42, 999999999999i64],
            "primary": {
                "status": 7,
                "value": 36.75,
                "unit": "degC"
            },
            "aux_samples": [
                { "status": 1, "value": 12.5, "unit": "V" },
                { "status": 2, "value": 4.25, "unit": "A" }
            ]
        });

        // Little-Endian round-trip
        let cdr_le =
            encode_cdr_dynamic(&reg, "robostudio_msgs/msg/DiagPacket", &sample).expect("encode LE");
        assert_eq!(&cdr_le[..4], &CDR_ENCAP_LE);
        let dec_le = decode_cdr_dynamic(&reg, "robostudio_msgs/msg/DiagPacket", &cdr_le)
            .expect("decode LE");
        assert_eq!(dec_le, sample);

        // Big-Endian round-trip
        let cdr_be = encode_cdr_dynamic_with_endian(
            &reg,
            "robostudio_msgs/msg/DiagPacket",
            &sample,
            Endian::Big,
        )
        .expect("encode BE");
        assert_eq!(&cdr_be[..4], &CDR_ENCAP_BE);
        assert_ne!(&cdr_le[4..], &cdr_be[4..]);
        let dec_be = decode_cdr_dynamic(&reg, "robostudio_msgs/msg/DiagPacket", &cdr_be)
            .expect("decode BE");
        assert_eq!(dec_be, sample);

        // Numeric series extraction
        let series = extract_numeric_series("imu", &dec_le);
        assert!(series.iter().any(|(k, v)| k == "imu.timestamp_s" && (*v - 42.125).abs() < 1e-9));
        assert!(series.iter().any(|(k, v)| k == "imu.accel[2]" && (*v - 9.8125).abs() < 1e-5));
        assert!(series.iter().any(|(k, v)| k == "imu.primary.value" && (*v - 36.75).abs() < 1e-9));
        assert!(series
            .iter()
            .any(|(k, v)| k == "imu.aux_samples[1].value" && (*v - 4.25).abs() < 1e-9));
    }

    #[test]
    fn enforces_exact_cdr_padding_offsets_relative_to_payload_start() {
        let schema = r#"
uint8 a
uint16 b
uint8 c
uint32 d
uint8 e
float64 f
"#;
        let reg = parse_ros2_msg_schema("test_msgs/msg/AlignCheck", schema).expect("parse");
        let val = json!({
            "a": 0x11,
            "b": 0x2233,
            "c": 0x44,
            "d": 0x55667788u32,
            "e": 0x99,
            "f": 3.5
        });
        let bytes = encode_cdr_dynamic(&reg, "test_msgs/msg/AlignCheck", &val).expect("encode");
        // Header: 4 bytes
        // Payload layout:
        // [0] a (u8)
        // [1] pad (1 byte for u16 alignment)
        // [2..4] b (u16 LE)
        // [4] c (u8)
        // [5..8] pad (3 bytes for u32 alignment)
        // [8..12] d (u32 LE)
        // [12] e (u8)
        // [13..16] pad (3 bytes for f64 alignment -> offset 16 is 8-byte aligned!)
        // [16..24] f (f64 LE)
        assert_eq!(bytes.len(), 4 + 24);
        assert_eq!(bytes[4], 0x11);
        assert_eq!(bytes[5], 0x00);
        assert_eq!(&bytes[6..8], &0x2233u16.to_le_bytes());
        assert_eq!(bytes[8], 0x44);
        assert_eq!(&bytes[9..12], &[0, 0, 0]);
        assert_eq!(&bytes[12..16], &0x55667788u32.to_le_bytes());
        assert_eq!(bytes[16], 0x99);
        assert_eq!(&bytes[17..20], &[0, 0, 0]);
        assert_eq!(&bytes[20..28], &3.5f64.to_le_bytes());

        let decoded = decode_cdr_dynamic(&reg, "test_msgs/msg/AlignCheck", &bytes).expect("decode");
        assert_eq!(decoded, val);
    }

    #[test]
    fn rejects_bounded_sequence_overflow() {
        let schema = "int32[<=2] items\n";
        let reg = parse_ros2_msg_schema("test_msgs/msg/Bounded", schema).expect("parse");
        let err = encode_cdr_dynamic(&reg, "test_msgs/msg/Bounded", &json!({ "items": [1, 2, 3] }))
            .expect_err("must reject overflow");
        assert!(err.contains("exceeds bound"));
    }
}
