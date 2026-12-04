// File        : axi4_mem.svh
// Description : Sparse byte memory of the axi4 slave, held in pages of 4 KB so that full frames
//               stay small. The slave writes the bytes whose strobe is set; the environment
//               reads and writes it directly, as software would the DDR. A byte never written
//               reads as X.

class axi4_mem_page extends uvm_object;

  `uvm_object_utils(axi4_mem_page)

  logic [7:0] b [4096];

  function new(string name = "axi4_mem_page");
    super.new(name);
    foreach (b[i]) b[i] = 8'hxx;
  endfunction

endclass

class axi4_mem extends uvm_object;

  `uvm_object_utils(axi4_mem)

  local axi4_mem_page pg [longint unsigned];

  function new(string name = "axi4_mem");
    super.new(name);
  endfunction

  function void write_byte(longint unsigned a, logic [7:0] d);
    longint unsigned p = a >> 12;
    if (!pg.exists(p)) pg[p] = axi4_mem_page::type_id::create("page");
    pg[p].b[a[11:0]] = d;
  endfunction

  function logic [7:0] read_byte(longint unsigned a);
    longint unsigned p = a >> 12;
    return pg.exists(p) ? pg[p].b[a[11:0]] : 8'hxx;
  endfunction

  function logic [31:0] read_word(longint unsigned a);
    for (int k = 0; k < 4; k++) read_word[8 * k +: 8] = read_byte(a + k);
  endfunction

  function void write_word(longint unsigned a, logic [31:0] d);
    for (int k = 0; k < 4; k++) write_byte(a + k, d[8 * k +: 8]);
  endfunction

  function void clear();
    pg.delete();
  endfunction

  // Pages holding at least one byte written.
  function int unsigned pages();
    return pg.num();
  endfunction

endclass
