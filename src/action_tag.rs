use crate::model::HolderLabel;
use serde::{Deserialize, Serialize};

/// An action tag is a JSON string. Executor tags use inline storage, while
/// legacy actions retain their original unbounded strings.
#[derive(Debug, Serialize, Deserialize)]
#[serde(untagged)]
pub enum ActionTag {
    Legacy(String),
    Inline(HolderLabel),
}

impl Clone for ActionTag {
    fn clone(&self) -> Self {
        match self {
            Self::Legacy(tag) => Self::Legacy(tag.clone()),
            Self::Inline(tag) => Self::Inline(*tag),
        }
    }

    fn clone_from(&mut self, source: &Self) {
        match (self, source) {
            (Self::Legacy(tag), Self::Legacy(source)) => tag.clone_from(source),
            (tag, source) => *tag = source.clone(),
        }
    }
}

impl std::ops::Deref for ActionTag {
    type Target = str;

    fn deref(&self) -> &str {
        match self {
            Self::Legacy(tag) => tag,
            Self::Inline(tag) => tag.as_str(),
        }
    }
}

impl PartialEq for ActionTag {
    fn eq(&self, other: &Self) -> bool {
        **self == **other
    }
}

impl Eq for ActionTag {}
