//! One numeric schema for human-readable CSV and bounded Parquet row groups.
use parquet::basic::{Compression, ZstdLevel};
use parquet::data_type::DoubleType;
use parquet::file::metadata::KeyValue;
use parquet::file::properties::WriterProperties;
use parquet::file::writer::SerializedFileWriter;
use parquet::schema::parser::parse_message_type;
use std::error::Error;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;
use std::sync::Arc;

const NAMES: [&str; 21] = [
    "t",
    "theta",
    "frame_err",
    "obs_raw_err",
    "w_true",
    "w_est",
    "w_obs",
    "id_meas",
    "iq_meas",
    "id_true",
    "iq_true",
    "vd",
    "vq",
    "torque",
    "starting",
    "trusted",
    "iq_target",
    "pos_true",
    "pos_est",
    "pos_target",
    "hall_raw",
];
const GROUP: usize = 32768;
type Row = [f64; NAMES.len()];
pub enum Trace {
    Csv(BufWriter<File>),
    Parquet(Box<SerializedFileWriter<File>>, Vec<Row>),
}

impl Trace {
    pub fn create(path: &str, settings: String) -> Result<Self, Box<dyn Error>> {
        match Path::new(path).extension().and_then(|x| x.to_str()) {
            Some("parquet") => {
                let fields = NAMES
                    .map(|name| format!("REQUIRED DOUBLE {name};"))
                    .join(" ");
                let schema = parse_message_type(&format!("message simulation {{ {fields} }}"))?;
                let props = WriterProperties::builder()
                    .set_compression(Compression::ZSTD(ZstdLevel::default()))
                    .set_key_value_metadata(Some(vec![
                        KeyValue::new("oxifoc.sim_args".into(), settings),
                        KeyValue::new("oxifoc.foc_freq_hz".into(), super::FOC_HZ.to_string()),
                    ]))
                    .set_dictionary_enabled(false)
                    .build();
                let writer = SerializedFileWriter::new(
                    File::create(path)?,
                    Arc::new(schema),
                    Arc::new(props),
                )?;
                Ok(Self::Parquet(Box::new(writer), Vec::with_capacity(GROUP)))
            }
            _ => {
                let mut writer = BufWriter::new(File::create(path)?);
                writeln!(writer, "{}", NAMES.join(","))?;
                Ok(Self::Csv(writer))
            }
        }
    }

    pub fn push(&mut self, row: Row) -> Result<(), Box<dyn Error>> {
        match self {
            Self::Csv(w) => {
                for (idx, value) in row.iter().enumerate() {
                    if idx != 0 {
                        write!(w, ",")?;
                    }
                    if idx == 0 {
                        write!(w, "{value:.6}")?;
                    } else {
                        write!(w, "{}", *value as f32)?;
                    }
                }
                writeln!(w)?;
            }
            Self::Parquet(writer, rows) => {
                rows.push(row);
                if rows.len() == GROUP {
                    Self::flush_group(writer, rows)?;
                }
            }
        }
        Ok(())
    }

    fn flush_group(
        writer: &mut SerializedFileWriter<File>,
        rows: &mut Vec<Row>,
    ) -> Result<(), Box<dyn Error>> {
        if rows.is_empty() {
            return Ok(());
        }
        let mut group = writer.next_row_group()?;
        let mut values = Vec::with_capacity(rows.len());
        for idx in 0..NAMES.len() {
            let mut col = group.next_column()?.ok_or("missing trace column")?;
            values.clear();
            values.extend(rows.iter().map(|row| row[idx]));
            col.typed::<DoubleType>().write_batch(&values, None, None)?;
            col.close()?;
        }
        group.close()?;
        rows.clear();
        Ok(())
    }

    pub fn finish(self) -> Result<(), Box<dyn Error>> {
        match self {
            Self::Csv(mut w) => w.flush()?,
            Self::Parquet(mut writer, mut rows) => {
                Self::flush_group(&mut writer, &mut rows)?;
                writer.close()?;
            }
        }
        Ok(())
    }
}
