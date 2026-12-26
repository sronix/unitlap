//! A strict reader for the JSON that the export writes, so that the tests need no other
//! program. Strings with escapes are an error, because the export has none.

#[derive(Debug, PartialEq)]
pub enum Json {
    Null,
    Bool(bool),
    Number(f64),
    Text(String),
    List(Vec<Json>),
    Object(Vec<(String, Json)>),
}

impl Json {
    /// Reads one document that ends with a newline and nothing else.
    pub fn document(text: &str) -> Self {
        let mut rest = text.strip_suffix('\n').expect("a newline at the end");
        let value = read(&mut rest);
        assert_eq!(rest, "", "text after the document");
        value
    }

    /// The field at a path such as `track.road`. An index selects from a list.
    pub fn at(&self, path: &str) -> &Self {
        path.split('.').fold(self, |value, step| match value {
            Self::List(items) => &items[step.parse::<usize>().expect("an index")],
            Self::Object(fields) => {
                let mut found = fields.iter().filter(|(name, _)| name == step);
                let (_, value) = found.next().unwrap_or_else(|| panic!("no {step}"));
                assert!(found.next().is_none(), "{step} is there twice");
                value
            }
            _ => panic!("{step} of a single value"),
        })
    }

    pub fn list(&self) -> &[Self] {
        match self {
            Self::List(items) => items,
            _ => panic!("not a list: {self:?}"),
        }
    }

    pub fn number(&self) -> f64 {
        match self {
            Self::Number(value) => *value,
            _ => panic!("not a number: {self:?}"),
        }
    }

    pub fn numbers(&self) -> Vec<f64> {
        self.list().iter().map(Self::number).collect()
    }

    pub fn text(&self) -> &str {
        match self {
            Self::Text(value) => value,
            _ => panic!("not a string: {self:?}"),
        }
    }
}

fn read(rest: &mut &str) -> Json {
    match rest.chars().next().expect("a value") {
        '{' => Json::Object(items(rest, '}', |rest| {
            let Json::Text(name) = read(rest) else {
                panic!("a name is a string");
            };
            take(rest, ":");
            (name, read(rest))
        })),
        '[' => Json::List(items(rest, ']', read)),
        '"' => {
            let (value, after) = rest[1..].split_once('"').expect("the string ends");
            assert!(!value.contains(|c: char| c == '\\' || c.is_control()));
            *rest = after;
            Json::Text(value.to_owned())
        }
        _ => {
            let end = rest.find([',', ']', '}']).unwrap_or(rest.len());
            let (word, after) = rest.split_at(end);
            *rest = after;
            match word {
                "null" => Json::Null,
                "true" => Json::Bool(true),
                "false" => Json::Bool(false),
                _ => Json::Number(number(word)),
            }
        }
    }
}

/// Rust reads more notations than JSON allows, such as `inf`, `+1`, `.5` and `01`.
fn number(word: &str) -> f64 {
    let digits = word.strip_prefix('-').unwrap_or(word);
    let whole = digits.split(['.', 'e']).next().unwrap_or_default();
    let is_digits = |part: &str| !part.is_empty() && part.bytes().all(|b| b.is_ascii_digit());
    assert!(is_digits(whole), "{word}");
    assert!(whole == "0" || !whole.starts_with('0'), "{word}");
    if let Some((_, after)) = digits.split_once('.') {
        assert!(
            is_digits(after.split('e').next().unwrap_or_default()),
            "{word}"
        );
    }
    let value: f64 = word.parse().expect("a number");
    assert!(value.is_finite(), "{word}");
    value
}

fn items<T>(rest: &mut &str, end: char, mut item: impl FnMut(&mut &str) -> T) -> Vec<T> {
    let mut items = Vec::new();
    *rest = &rest[1..];
    if let Some(after) = rest.strip_prefix(end) {
        *rest = after;
        return items;
    }
    loop {
        items.push(item(rest));
        if let Some(after) = rest.strip_prefix(end) {
            *rest = after;
            return items;
        }
        take(rest, ",");
    }
}

fn take(rest: &mut &str, expected: &str) {
    *rest = rest
        .strip_prefix(expected)
        .unwrap_or_else(|| panic!("no {expected:?} before {:.40}", *rest));
}
