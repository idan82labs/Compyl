//! The interface through which a contact solver consumes contacts.
//!
//! The dynamics core's contact-solver slice had not published its own trait when this crate
//! was written, so the minimal one is defined here; if the core defines one, an adapter is a
//! few lines (`Collider` implements whatever it needs through [`ContactSource::contacts`]).

use crate::collider::Collider;
use crate::contact::Contact;
use crate::CollideError;
use forma_dyn::{Data, Model};

/// Something that produces the contacts of a state, in MuJoCo's conventions.
pub trait ContactSource {
    /// Contacts for the body poses in `data` (after forward kinematics), written to `out`
    /// (cleared first). Order is deterministic; `Contact::key` identifies a contact across
    /// steps for warm starts.
    fn contacts(
        &mut self,
        model: &Model,
        data: &Data,
        out: &mut Vec<Contact>,
    ) -> Result<(), CollideError>;
}

impl ContactSource for Collider {
    fn contacts(
        &mut self,
        _model: &Model,
        data: &Data,
        out: &mut Vec<Contact>,
    ) -> Result<(), CollideError> {
        self.update(data);
        self.collide(out)
    }
}
