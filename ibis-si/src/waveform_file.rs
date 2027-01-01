//! Write the waveform through the same open file that passed the alias checks.

use serde::Serialize;
use std::{
    fs::File,
    io::{self, Seek, Write},
    path::{Path, PathBuf},
};

pub(super) fn write(
    path: &Path,
    inputs: &[(PathBuf, File)],
    waveform: &impl Serialize,
) -> io::Result<()> {
    let mut file = open(path, inputs)?;
    let bytes = serde_json::to_vec(waveform)?;
    // A pipe or device has no previous file length to clear.
    if is_regular_file(&file)? {
        file.rewind()?;
        file.set_len(0)?;
    }
    file.write_all(&bytes)
}

#[cfg(any(unix, windows))]
fn open(path: &Path, inputs: &[(PathBuf, File)]) -> io::Result<File> {
    let file = File::options()
        .write(true)
        .create(true)
        .truncate(false)
        .open(path)?;
    if same_file(&file, &stdout_file()?)? {
        return Err(io::Error::other("waveform_file: destination shares stdout"));
    }
    for (name, input) in inputs {
        if same_file(&file, input)? {
            return Err(io::Error::other(format!(
                "waveform_file: destination would overwrite the input {}",
                name.display()
            )));
        }
    }
    Ok(file)
}

// Without handle identities, only a newly created file is provably distinct.
#[cfg(not(any(unix, windows)))]
fn open(path: &Path, _: &[(PathBuf, File)]) -> io::Result<File> {
    File::create_new(path)
}

#[cfg(any(unix, windows))]
fn stdout_file() -> io::Result<File> {
    #[cfg(unix)]
    let handle = std::os::fd::AsFd::as_fd(&io::stdout()).try_clone_to_owned()?;
    #[cfg(windows)]
    let handle = std::os::windows::io::AsHandle::as_handle(&io::stdout()).try_clone_to_owned()?;
    Ok(handle.into())
}

#[cfg(unix)]
fn same_file(a: &File, b: &File) -> io::Result<bool> {
    use std::os::unix::fs::MetadataExt;
    let a = a.metadata()?;
    let b = b.metadata()?;
    Ok((a.dev(), a.ino()) == (b.dev(), b.ino()))
}

#[cfg(windows)]
fn same_file(a: &File, b: &File) -> io::Result<bool> {
    use winapi_util::file::{information, typ};
    // A pipe or console used as stdout is distinct from a disk file.
    // For like kinds, propagate an identity lookup failure before any write.
    let kind_a = typ(a)?;
    let kind_b = typ(b)?;
    if kind_a.is_disk() != kind_b.is_disk() || kind_a.is_pipe() != kind_b.is_pipe() {
        return Ok(false);
    }
    let a = information(a)?;
    let b = information(b)?;
    Ok((a.volume_serial_number(), a.file_index()) == (b.volume_serial_number(), b.file_index()))
}

#[cfg(not(windows))]
fn is_regular_file(file: &File) -> io::Result<bool> {
    Ok(file.metadata()?.is_file())
}

#[cfg(windows)]
fn is_regular_file(file: &File) -> io::Result<bool> {
    Ok(winapi_util::file::typ(file)?.is_disk())
}

#[cfg(all(test, any(unix, windows)))]
mod tests {
    use super::*;
    use serde::Serializer;
    use std::fs;

    // Make the directory change at a known point between validation and
    // writing, without racing a second thread against the file system.
    struct ReplaceDestination<'a> {
        path: &'a Path,
        moved: &'a Path,
        input: &'a Path,
    }

    impl Serialize for ReplaceDestination<'_> {
        fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
            fs::rename(self.path, self.moved).unwrap();
            fs::hard_link(self.input, self.path).unwrap();
            serializer.serialize_str("new waveform")
        }
    }

    #[test]
    fn checked_handles_survive_input_and_destination_renames() {
        let dir = std::env::temp_dir().join(format!("ibis-si-waveform-{}", std::process::id()));
        fs::create_dir(&dir).unwrap();
        let input = dir.join("input");
        let moved_input = dir.join("moved-input");
        fs::write(&input, b"original input").unwrap();
        let inputs = [(input.clone(), File::open(&input).unwrap())];
        fs::rename(&input, &moved_input).unwrap();
        fs::write(&input, b"replacement input").unwrap();

        let error = write(&moved_input, &inputs, &"waveform").unwrap_err();
        assert!(error.to_string().contains("would overwrite"));
        assert_eq!(fs::read(&moved_input).unwrap(), b"original input");

        let path = dir.join("waveform");
        let moved = dir.join("moved-waveform");
        fs::write(&path, b"old waveform with a longer tail").unwrap();
        let waveform = ReplaceDestination {
            path: &path,
            moved: &moved,
            input: &moved_input,
        };
        write(&path, &inputs, &waveform).unwrap();
        assert_eq!(fs::read(moved).unwrap(), br#""new waveform""#);
        assert_eq!(fs::read(path).unwrap(), b"original input");
        assert_eq!(fs::read(input).unwrap(), b"replacement input");
        drop(inputs);
        fs::remove_dir_all(dir).unwrap();
    }
}
