// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::fmt;

use serde::{
    Deserialize, Deserializer,
    de::{Error, MapAccess, SeqAccess, Visitor},
};
use serde_json::{Map, Number, Value, map::Entry};

pub(super) fn decode(bytes: &[u8]) -> serde_json::Result<Value> {
    serde_json::from_slice::<UniqueValue>(bytes).map(|value| value.0)
}

struct UniqueValue(Value);

impl<'de> Deserialize<'de> for UniqueValue {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        deserializer.deserialize_any(UniqueJson).map(Self)
    }
}

struct UniqueJson;

impl<'de> Visitor<'de> for UniqueJson {
    type Value = Value;

    fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str("JSON with unique object members")
    }

    fn visit_unit<E: Error>(self) -> Result<Value, E> {
        Ok(Value::Null)
    }

    fn visit_bool<E: Error>(self, value: bool) -> Result<Value, E> {
        Ok(Value::Bool(value))
    }

    fn visit_i64<E: Error>(self, value: i64) -> Result<Value, E> {
        Ok(Value::from(value))
    }

    fn visit_u64<E: Error>(self, value: u64) -> Result<Value, E> {
        Ok(Value::from(value))
    }

    fn visit_f64<E: Error>(self, value: f64) -> Result<Value, E> {
        Number::from_f64(value)
            .map(Value::Number)
            .ok_or_else(|| E::custom("Non-finite JSON number"))
    }

    fn visit_str<E: Error>(self, value: &str) -> Result<Value, E> {
        Ok(Value::String(value.to_owned()))
    }

    fn visit_string<E: Error>(self, value: String) -> Result<Value, E> {
        Ok(Value::String(value))
    }

    fn visit_seq<A: SeqAccess<'de>>(self, mut sequence: A) -> Result<Value, A::Error> {
        let mut result = Vec::new();
        while let Some(UniqueValue(value)) = sequence.next_element()? {
            result.push(value);
        }
        Ok(Value::Array(result))
    }

    fn visit_map<A: MapAccess<'de>>(self, mut object: A) -> Result<Value, A::Error> {
        let mut result = Map::new();
        while let Some(name) = object.next_key::<String>()? {
            let Entry::Vacant(slot) = result.entry(name) else {
                return Err(A::Error::custom("Duplicate observation field"));
            };
            let UniqueValue(value) = object.next_value()?;
            slot.insert(value);
        }
        Ok(Value::Object(result))
    }
}

#[cfg(test)]
mod tests {
    use super::decode;

    #[test]
    fn rejects_duplicate_members_inside_source_frames() {
        for frame in [
            br#"{"Feedback":{"sequence":8,"sequence":9}}"#.as_slice(),
            br#"{"Receipt":{"outcome":[{"result":1,"result":2}]}}"#,
        ] {
            assert!(
                decode(frame)
                    .unwrap_err()
                    .to_string()
                    .contains("Duplicate observation field")
            );
        }
    }
}
