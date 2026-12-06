//! The interface through which the contact solver consumes contacts: the dynamics core's
//! [`forma_dyn::contact::ContactSource`] (it owns the trait and the contact type), implemented
//! by [`Collider`].

use crate::collider::Collider;
use crate::contact::Contact;
pub use forma_dyn::contact::ContactSource;
use forma_dyn::{Data, DynError, Model};

impl ContactSource for Collider {
    /// Geom poses from `data`'s kinematics, then one collision pass (`out` cleared first).
    fn contacts(
        &mut self,
        _model: &Model,
        data: &Data,
        out: &mut Vec<Contact>,
    ) -> Result<(), DynError> {
        self.update(data);
        self.collide(out).map_err(DynError::from)
    }
}
