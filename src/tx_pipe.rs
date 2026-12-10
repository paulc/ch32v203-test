use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::pipe::Pipe;

const PIPE_LEN: usize = 256;

pub type TxPipe = Pipe<CriticalSectionRawMutex, PIPE_LEN>;

pub struct TxSink(pub &'static TxPipe);

impl TxSink {
    pub fn push(&self, mut data: &[u8]) -> Result<(), ()> {
        while !data.is_empty() {
            match self.0.try_write(data) {
                Ok(n) => data = &data[n..],
                Err(_) => return Err(()), // pipe full
            }
        }
        Ok(())
    }
}

impl ufmt::uWrite for TxSink {
    type Error = ();
    fn write_str(&mut self, s: &str) -> Result<(), ()> {
        let mut rest = s.as_bytes();
        // Translate '\n' to '\r\n'
        while let Some(i) = rest.iter().position(|&b| b == b'\n') {
            let (head, tail) = rest.split_at(i);
            self.push(head)?;
            if head.last() != Some(&b'\r') {
                self.push(b"\r")?;
            }
            self.push(b"\n")?;
            rest = &tail[1..];
        }
        self.push(rest)
    }
}
