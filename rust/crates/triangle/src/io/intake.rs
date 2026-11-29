//! The intake seam (issue #78): the parse-and-convert phase that
//! turns the four interchange files (.node/.poly/.ele/.area) into
//! MeshInput behind one interface. The four functions take an open
//! reader, call the triangle-io readers over their neutral types and
//! convert the parsed files into the owned MeshInput exactly where
//! the inline api.rs seam did before the rung; the public read_*
//! wrappers of api.rs are filename adapters over this module
//! (File::open plus one call, the open's error wrapping into
//! Error::Io at the adapter, D31's equivalence class).
//!
//! The neutral triangle-io types stay below the interface: nothing
//! in the signatures references them, so this module owns the whole
//! neutral-to-owned distance. The error mapping is the one the
//! inline seam carried (issue #70): triangle_io::Error::Read
//! (TRI_FILE_READ, a fgets NULL) converts into Error::Io with the
//! same io::Error payload, Error::Input (the raw -1 TODO returns)
//! into Error::Input with the exact TRI_FAILURE payload - the
//! public error surface is unchanged.
//!
//! Assignment: the conversion shares of the triangle_api.c read
//! rows (triangle_read_* at triangle_api.c:493-555) and the
//! file_readnodes_internal fill (triangle_io.c:432-546) of
//! docs/function-mapping.md (the issue #78 migration table);
//! MeshInput::check stays in input.rs (the triangle_helper.c
//! validation mirror, called by triangulate/load_mesh, not by the
//! readers).

use std::io;

use crate::error::Error;
use crate::input::{Hole, MeshInput, Point2, Region};

/// The triangle-io error conversion at the intake seam: Error::Read
/// (TRI_FILE_READ, a fgets NULL) carries into Error::Io unchanged,
/// Error::Input (the raw -1 TODO returns) into Error::Input with the
/// same payload - the public error surface is identical to the
/// pre-extraction readers (issue #70).
fn io_error(e: triangle_io::Error) -> Error {
    match e {
        triangle_io::Error::Read(err) => Error::Io(err),
        triangle_io::Error::Input(msg) => Error::Input(msg),
    }
}

/// The conversion of a parsed .node section into the owned MeshInput
/// (file_readnodes_internal's fill, triangle_io.c:432-546): the lists
/// append exactly like C's pushes, the attribute count overwrites
/// where C's store sits (491), and the poly zero-count arm clears
/// the points (472-477) without touching the attribute count - the
/// parser reports the arm in NodeFile::separate_file.
fn load_nodes(io: &mut MeshInput, nodes: &triangle_io::NodeFile) {
    if nodes.separate_file {
        io.points.clear();
        return;
    }
    io.attributes_per_point = nodes.attributes_per_point.max(0) as usize;
    io.points
        .extend(nodes.points.iter().map(|p| Point2 { x: p.x, y: p.y }));
    io.point_attributes
        .extend_from_slice(&nodes.point_attributes);
    io.point_markers.extend_from_slice(&nodes.point_markers);
}

/// triangle_read_nodes' parse-and-convert (triangle_api.c:493-508):
/// the .node reader over the open input, the fill above, and the
/// firstnumber propagation (the .node reader captures it from the
/// first vertex's number field, triangle_io.c:479-481).
pub(crate) fn read_nodes(
    r: impl io::Read,
    io: &mut MeshInput,
    firstnode: &mut i32,
) -> Result<(), Error> {
    let nodes = triangle_io::read_node_file(r).map_err(io_error)?;
    load_nodes(io, &nodes);
    *firstnode = nodes.first_number;
    Ok(())
}

/// triangle_read_poly's parse-and-convert (triangle_api.c:509-523):
/// the .poly reader over the open input, the shared node fill, the
/// segments/holes/regions extends, and the conditional firstnumber
/// propagation - the zero-count arm leaves it to the separate .node
/// read (triangle_io.c:472-477).
pub(crate) fn read_poly(
    r: impl io::Read,
    io: &mut MeshInput,
    firstnode: &mut i32,
) -> Result<(), Error> {
    let poly = triangle_io::read_poly_file(r).map_err(io_error)?;
    load_nodes(io, &poly.nodes);
    if !poly.nodes.separate_file {
        *firstnode = poly.nodes.first_number;
    }
    io.segments.extend(poly.segments.iter());
    io.segment_markers.extend(poly.segment_markers.iter());
    io.holes
        .extend(poly.holes.iter().map(|h| Hole { x: h.x, y: h.y }));
    io.regions.extend(poly.regions.iter().map(|reg| Region {
        x: reg.x,
        y: reg.y,
        attribute: reg.attribute,
        max_area: reg.max_area,
    }));
    Ok(())
}

/// triangle_read_elements' parse-and-convert (triangle_api.c:
/// 525-539): the .ele reader over the open input and the elements
/// fill.
pub(crate) fn read_elements(r: impl io::Read, io: &mut MeshInput) -> Result<(), Error> {
    let ele = triangle_io::read_ele_file(r).map_err(io_error)?;
    // C: numberofcorners is pinned to 3 (triangle_io.c:769).
    io.corners_per_element = ele.corners_per_element;
    io.attributes_per_element = ele.attributes_per_element.max(0) as usize;
    io.elements.extend_from_slice(&ele.elements);
    io.element_attributes
        .extend_from_slice(&ele.element_attributes);
    Ok(())
}

/// triangle_read_area's parse-and-convert (triangle_api.c:541-555):
/// the .area reader over the open input and the areas extend.
pub(crate) fn read_area(r: impl io::Read, io: &mut MeshInput) -> Result<(), Error> {
    // C reads io->numberoftriangles, which file_readelements set
    // from the .ele header; the owned list derives it
    // (corners_per_element is pinned to 3 there, 0 on a fresh
    // input).
    let numelements = io
        .elements
        .len()
        .checked_div(io.corners_per_element.max(1))
        .unwrap_or(0);
    let area = triangle_io::read_area_file(r, numelements).map_err(io_error)?;
    io.triangle_areas.extend(area.areas.iter());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    /// The seam's end-to-end feeding form: the format text piped
    /// through a cursor, no temp file, never the C oracle binary.
    fn fed(src: &str) -> Cursor<Vec<u8>> {
        Cursor::new(src.as_bytes().to_vec())
    }

    #[test]
    fn nodes_cursor_fills_the_mesh_input_end_to_end() {
        // The .node text reaches MeshInput through the reader and
        // the fill in one call; the coordinates, attributes and
        // markers are the shared three_points fixture.
        let (points, attributes, markers) = crate::io::fixtures::three_points();
        let src = "3 2 1 1\n\
                   1 2.0 3.0 7.0 5\n\
                   2 -1.0 0.5 8.0 0\n\
                   3 4.0 -2.0 9.0 -3\n";
        let mut input = MeshInput::default();
        let mut firstnode = -1;
        read_nodes(fed(src), &mut input, &mut firstnode).expect("read_nodes");
        assert_eq!(input.points, points.to_vec());
        assert_eq!(input.point_attributes, attributes.to_vec());
        assert_eq!(input.point_markers, markers.to_vec());
        assert_eq!(input.attributes_per_point, 1);
        assert_eq!(firstnode, 1);
    }

    #[test]
    fn nodes_without_markers_or_attributes_leave_the_lists_empty() {
        // The presence variants (triangle_io.c:512-528): a zero
        // attribute and marker count keeps both lists empty and the
        // attribute store at 0, and the first row's number field
        // propagates the 0-based firstnumber (479-481).
        let src = "3 2 0 0\n0 0.0 0.0\n1 1.0 0.0\n2 0.0 1.0\n";
        let mut input = MeshInput::default();
        let mut firstnode = -1;
        read_nodes(fed(src), &mut input, &mut firstnode).expect("read_nodes");
        assert_eq!(input.points.len(), 3);
        assert!(input.point_attributes.is_empty());
        assert!(input.point_markers.is_empty());
        assert_eq!(input.attributes_per_point, 0);
        assert_eq!(firstnode, 0);
    }

    #[test]
    fn nodes_malformed_input_maps_to_error_input() {
        // The io_error mapping's Input arm: the raw -1 TODO failure
        // (here: fewer than three vertices, triangle_io.c:481)
        // surfaces as the crate's Error::Input with the exact
        // TRI_FAILURE payload.
        let src = "2 2 0 0\n1 0.0 0.0\n2 1.0 0.0\n";
        let mut input = MeshInput::default();
        let mut firstnode = 0;
        let err = read_nodes(fed(src), &mut input, &mut firstnode).unwrap_err();
        match err {
            Error::Input(msg) => assert_eq!(msg, "invalid input (TRI_FAILURE)"),
            other => panic!("expected Error::Input, got {:?}", other),
        }
    }

    #[test]
    fn nodes_empty_reader_maps_to_error_io() {
        // The io_error mapping's Read arm: a fgets NULL (here: the
        // empty reader) surfaces as Error::Io with the exact
        // TRI_FILE_READ io::Error payload (D31's equivalence class).
        let mut input = MeshInput::default();
        let mut firstnode = 0;
        let err = read_nodes(fed(""), &mut input, &mut firstnode).unwrap_err();
        match err {
            Error::Io(e) => assert_eq!(e.to_string(), "file read failure (TRI_FILE_READ)"),
            other => panic!("expected Error::Io, got {:?}", other),
        }
    }

    #[test]
    fn poly_cursor_fills_segments_markers_holes_and_regions() {
        // The full .poly conversion: the segments and their markers
        // (a missing marker field stores 0, triangle_io.c:596-600),
        // the holes, a region with both attribute and area fields,
        // and the embedded vertex section propagating firstnumber.
        let src = "4 2 0 1\n\
                   1 0.0 0.0 5\n2 1.0 0.0 6\n3 1.0 1.0 7\n4 0.0 1.0 8\n\
                   4 1\n\
                   1 1 2 3\n2 2 3\n3 3 4\n4 4 1\n\
                   1\n1 0.5 0.5\n\
                   1\n1 0.25 0.25 2.0 0.125\n";
        let mut input = MeshInput::default();
        let mut firstnode = -1;
        read_poly(fed(src), &mut input, &mut firstnode).expect("read_poly");
        assert_eq!(input.points.len(), 4);
        assert_eq!(input.point_markers, vec![5, 6, 7, 8]);
        assert_eq!(firstnode, 1);
        assert_eq!(input.segments, vec![[1, 2], [2, 3], [3, 4], [4, 1]]);
        assert_eq!(input.segment_markers, vec![3, 0, 0, 0]);
        assert_eq!(input.holes, vec![Hole { x: 0.5, y: 0.5 }]);
        assert_eq!(
            input.regions,
            vec![Region {
                x: 0.25,
                y: 0.25,
                attribute: 2.0,
                max_area: 0.125,
            }]
        );
    }

    #[test]
    fn poly_separate_file_arm_clears_points_only() {
        // The construction pin for the zero-count arm
        // (triangle_io.c:472-477): the parser reports separate_file,
        // the fill clears the points and leaves the attribute count
        // alone, and the conditional firstnumber propagation keeps
        // the caller's value for the separate .node read to set.
        let mut input = MeshInput {
            points: vec![Point2 { x: 0.0, y: 0.0 }],
            attributes_per_point: 2,
            ..MeshInput::default()
        };
        let mut firstnode = 7;
        let src = "0 2 5 1\n0\n0\n";
        read_poly(fed(src), &mut input, &mut firstnode).expect("read_poly");
        assert!(input.points.is_empty());
        assert_eq!(input.attributes_per_point, 2);
        assert_eq!(firstnode, 7);
    }

    #[test]
    fn elements_cursor_fills_corners_and_attributes() {
        // The elements conversion: the corner and attribute counts
        // overwrite where C's stores sit, the flat lists extend in
        // file order (triangle_api.c:525-539 over triangle_io.c:
        // 744-803).
        let src = "2 3 1\n1 0 1 2 7.5\n2 1 2 3 -8.0\n";
        let mut input = MeshInput::default();
        read_elements(fed(src), &mut input).expect("read_elements");
        assert_eq!(input.corners_per_element, 3);
        assert_eq!(input.attributes_per_element, 1);
        assert_eq!(input.elements, vec![0, 1, 2, 1, 2, 3]);
        assert_eq!(input.element_attributes, vec![7.5, -8.0]);
    }

    #[test]
    fn elements_pin_the_corners_and_skip_absent_attributes() {
        // The numberofcorners pin (triangle_io.c:769): a header
        // declaring six corners still stores three per element, and
        // a zero attribute count leaves the attribute list empty.
        let src = "1 6 0\n5 0 1 2 3 4 5\n";
        let mut input = MeshInput::default();
        read_elements(fed(src), &mut input).expect("read_elements");
        assert_eq!(input.corners_per_element, 3);
        assert_eq!(input.elements, vec![0, 1, 2]);
        assert!(input.element_attributes.is_empty());
        assert_eq!(input.attributes_per_element, 0);
    }

    #[test]
    fn area_after_elements_extends_the_area_list() {
        // The chain end to end: read_elements filled the flat list
        // and the corner count, read_area derives numelements = 6/3
        // = 2 exactly where C reads io->numberoftriangles, and the
        // areas extend in file order (a missing field stores -1.0,
        // triangle_io.c:865-867).
        let mut input = MeshInput::default();
        read_elements(fed("2 3 0\n1 0 1 2\n2 1 2 3\n"), &mut input).expect("read_elements");
        read_area(fed("2\n1 0.25\n2\n"), &mut input).expect("read_area");
        assert_eq!(input.triangle_areas, vec![0.25, -1.0]);
    }

    #[test]
    fn area_count_mismatch_maps_to_error_input() {
        // The .ele/.area consistency check (triangle_io.c:858-861)
        // raises the raw -1 TODO failure, which the seam maps onto
        // Error::Input with the exact TRI_FAILURE payload.
        let mut input = MeshInput::default();
        read_elements(fed("2 3 0\n1 0 1 2\n2 1 2 3\n"), &mut input).expect("read_elements");
        let err = read_area(fed("3\n"), &mut input).unwrap_err();
        match err {
            Error::Input(msg) => assert_eq!(msg, "invalid input (TRI_FAILURE)"),
            other => panic!("expected Error::Input, got {:?}", other),
        }
    }

    #[test]
    fn area_derivation_guards_a_zero_corner_count() {
        // The max(1) guard of the numelements derivation: a fresh
        // input (no elements, corners 0) divides by 1 and reads an
        // empty .area, and a hand-built input whose corner count
        // never came from the .ele pin derives three elements from
        // three flat corners instead of dividing by zero.
        let mut input = MeshInput::default();
        read_area(fed("0\n"), &mut input).expect("read_area");
        assert!(input.triangle_areas.is_empty());

        let mut pinned = MeshInput {
            elements: vec![0, 1, 2],
            ..MeshInput::default()
        };
        read_area(fed("3\n1 1.0\n2 2.0\n3 3.0\n"), &mut pinned).expect("read_area");
        assert_eq!(pinned.triangle_areas, vec![1.0, 2.0, 3.0]);
    }
}
