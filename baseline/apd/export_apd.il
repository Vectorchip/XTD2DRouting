; Export native APD database geometry and constraints. Coordinates and widths are in microns.
procedure(apdExport()
 let((pins nets pairs tracks vias details seen id pad bounds endpoints child branch net sym segment)
  pins=outfile("native_pads.csv")
  nets=outfile("native_nets.csv")
  pairs=outfile("native_pairs.csv")
  tracks=outfile("native_tracks.csv")
  vias=outfile("native_vias.csv")
  details=outfile("native_constraints.txt")
  fprintf(pins "reference,pad_number,net,x_um,y_um,width_um,height_um,first_layer,last_layer\n")
  fprintf(nets "net,layer_set\n")
  fprintf(pairs "pair_id,net_a,net_b\n")
  fprintf(tracks "net,kind,layer,width_um,start_x_um,start_y_um,end_x_um,end_y_um,center_x_um,center_y_um,clockwise\n")
  fprintf(vias "net,via_name,x_um,y_um,diameter_um,drill_um,first_layer,last_layer,fixed\n")
  fprintf(details "VERSION %L\nUNITS %L\nSTATS %L\n" axlVersion('fullVersion) axlDBGetDesignUnits() axlDBGetDesignStats())
  fprintf(details "LAYERS %L\n" axlSubclassRoute())
  fprintf(details "LAYER_SETS %L\n" axlGetParam("paramLayerSet")->??)
  fprintf(details "PHYSICAL_MODES %L\nSPACING_MODES %L\nSAMENET_MODES %L\n" axlCNSPhysicalModeGet('all) axlCNSSpacingModeGet('all) axlCNSSameNetModeGet('all))
  foreach(layer axlSubclassRoute() fprintf(details "SAME_NET_HOLE_CLEARANCE %s %L\n" layer axlCNSGetSameNet("" layer 'hole_hole)))
  foreach(layer axlXSectionGet(nil 'all) fprintf(details "STACKUP %L\n" layer->??))
  foreach(drc axlDBGetDesign()->drcs fprintf(details "NATIVE_DRC %L\n" drc->??))
  foreach(net axlDBGetDesign()->nets
   fprintf(details "NET_PROPERTIES %s %L\n" net->name axlDBGetProperties(net))
   fprintf(nets "%s,%s\n" net->name if(net->prop && net->prop->LAYERSET_GROUP then net->prop->LAYERSET_GROUP else "")))
  foreach(dp axlDBGetDesign()->diffpair
   fprintf(pairs "%s,%s,%s\n" dp->name car(dp->groupMembers)->name cadr(dp->groupMembers)->name))
  foreach(sym axlDBGetDesign()->symbols
   foreach(pin sym->pins
    pad=axlDBGetPad(pin 'composite "REGULAR")
    bounds=pad->bBox
    endpoints=pin->startEnd
    fprintf(pins "%s,%s,%s,%.6f,%.6f,%.6f,%.6f,%s,%s\n" sym->refdes pin->number if(pin->net then pin->net->name else "")
     xCoord(pin->xy) yCoord(pin->xy) xCoord(cadr(bounds))-xCoord(car(bounds)) yCoord(cadr(bounds))-yCoord(car(bounds)) car(endpoints) cadr(endpoints))
   )
  )
  seen=makeTable('seen nil)
  foreach(net axlDBGetDesign()->nets
   foreach(branch net->branches
    foreach(child branch->children
     unless(seen[child]
      seen[child]=t
      cond(
       (child->objType=="via"
        pad=axlDBGetPad(child 'composite "REGULAR")
        bounds=pad->bBox
        fprintf(vias "%s,%s,%.6f,%.6f,%.6f,%.6f,%s,%s,%L\n" net->name child->name xCoord(child->xy) yCoord(child->xy)
         xCoord(cadr(bounds))-xCoord(car(bounds)) child->definition->drillDiameter car(child->startEnd) cadr(child->startEnd) if(axlDBIsFixed(child) then t else nil))
       )
       (child->objType=="path"
        foreach(segment child->segments
         endpoints=segment->startEnd
         fprintf(tracks "%s,%s,%s,%.6f,%.6f,%.6f,%.6f,%.6f," net->name segment->objType segment->layer segment->width
          xCoord(car(endpoints)) yCoord(car(endpoints)) xCoord(cadr(endpoints)) yCoord(cadr(endpoints)))
         if(segment->objType=="arc" then
          fprintf(tracks "%.6f,%.6f,%L\n" xCoord(segment->xy) yCoord(segment->xy) segment->isClockwise)
         else fprintf(tracks ",,\n"))
        )
       )
       (child->objType=="pin" nil)
       (t fprintf(details "UNSUPPORTED_COPPER %s %L\n" net->name child->??))
      )
     )
    )
   )
  )
  foreach(domain '(physical spacing)
   foreach(cset axlCnsList(domain)
    foreach(layer axlSubclassRoute()
     fprintf(details "CSET %s %s %s %L\n" domain cset layer
      if(domain=='physical then axlCNSGetPhysical(cset layer nil) else axlCNSGetSpacing(cset layer nil)))
    )
   )
  )
  foreach(nc axlDBGetDesign()->netclass fprintf(details "NETCLASS %s %L\n" nc->name axlDBGetProperties(nc)))
  foreach(table axlCnsClassTableFind('netclass) fprintf(details "CLASS_TABLE %L\n" table->??))
  foreach(region axlDBGetDesign()->region fprintf(details "REGION %L\n" region->??))
  close(pins) close(nets) close(pairs) close(tracks) close(vias) close(details)
  id=outfile("export.ok") fprintf(id "OK\n") close(id)
 ))
apdExport()
