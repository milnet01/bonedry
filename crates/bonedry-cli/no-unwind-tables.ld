/* Leaves the unwind tables out of the release program; build.rs says why. */
SECTIONS { /DISCARD/ : { *(.eh_frame) *(.eh_frame.*) *(.gcc_except_table) *(.gcc_except_table.*) } }
INSERT AFTER .text;
